// SPDX-License-Identifier: GPL-2.0
/*
 * scanout.c - Stage 4 Zero-Copy Hardware Scan-Out for Unisoc UMS9230 (qogirl6)
 * DPU r5p0 (0x31000000) + IOMMU VAU (0x31000800).
 *
 * Adapted from gahingwoo/wddm-mali-g52's RK3576 VOP2 scanout.c for UMS9230:
 *   - UMS9230 DPU r5p0 shares a single 4 KiB page (0x31000000) with its
 *     dedicated 1-level flat-table IOMMU VAU (0x31000800, 256 MiB IOVA window
 *     0x30000000..0x3FFFFFFF).
 *   - Because VAOR_BYPASS (bit 4 of VAU_CFG = 0x13) bypasses addresses outside
 *     [0x30000000..0x3FFFFFFF], the UEFI framebuffer in DRAM (>= 0x80000000)
 *     continues scanning out its physical address seamlessly when the IOMMU is
 *     toggled on/off or when returning to BasicDisplay / bugcheck.
 *   - Each mapped native-size primary gets a 1 MiB-aligned IOVA slot whose
 *     pages are entered directly as raw 32-bit PFNs in the 256 KiB flat table.
 *   - A zero-copy hardware flip is two register writes:
 *       DPU_LAY0_ADDR0 (0x030) = P->ScanIova
 *       DPU_CTRL       (0x004) = BIT_DPU_REG_UPDATE (1 << 2)
 *   - SAFETY:
 *       * Never uses RtlZeroMemory on MmNonCached (avoids ARM64 DC ZVA fault).
 *       * Verifies live DPU Layer 0 + DPI mode + IOMMU VAU version read-only
 *         before marking ScanReady = TRUE.
 *       * Defaults to ScanOut = 0 on initial bring-up (using the fast cached
 *         ShowPrimary path); enable live with `m5test scan 1` or persist with
 *         `m5test scan 5`. Any IOMMU fault automatically falls back to A->Fb.
 */
#include "maliwddm.h"

/* UMS9230 DPU r5p0 + IOMMU VAU (qogirl6.dtsi, dpu_r5p0.c, sprd_iommuvau) */
#define DPU_PA                  0x31000000ULL
#define DPU_SIZE                0x1000u

#define DPU_VERSION             0x000u
#define DPU_CTRL                0x004u
#define DPU_CFG0                0x008u
#define DPU_LAY0_ADDR0          0x030u
#define DPU_LAY0_CTRL           0x040u
#define DPU_LAY0_SIZE           0x044u
#define DPU_LAY0_PITCH          0x048u

#define BIT_DPU_REG_UPDATE      (1u << 2)
#define BIT_DPU_IF_EDPI         (1u << 0)
#define BIT_DPU_LAY_EN          (1u << 0)

#define VAU_BASE                0x800u
#define VAU_VER                 (VAU_BASE + 0x00u)
#define VAU_CFG                 (VAU_BASE + 0x04u)
#define VAU_UPDATE              (VAU_BASE + 0x08u)
#define VAU_FIRST_PPN           (VAU_BASE + 0x10u)
#define VAU_DEFAULT_PPN_RD      (VAU_BASE + 0x14u)
#define VAU_DEFAULT_PPN_WR      (VAU_BASE + 0x18u)
#define VAU_FIRST_VPN           (VAU_BASE + 0x1Cu)
#define VAU_VPN_RANGE           (VAU_BASE + 0x20u)
#define VAU_PT_UPDATE_QOS       (VAU_BASE + 0x34u)
#define VAU_FAULT_RD_VA         (VAU_BASE + 0x54u)
#define VAU_FAULT_INV_RD        (VAU_BASE + 0x5Cu)
#define VAU_INT_EN              (VAU_BASE + 0xA0u)
#define VAU_INT_CLR             (VAU_BASE + 0xA4u)
#define VAU_INT_STS             (VAU_BASE + 0xA8u)
#define VAU_INT_RAW             (VAU_BASE + 0xACu)

/* VAU_CFG: BIT(4) VAOR_BYPASS | BIT(1) GATE_EN | BIT(0) MMU_EN */
#define VAU_CFG_MMU_EN          (1u << 0)
#define VAU_CFG_GATE_EN         (1u << 1)
#define VAU_CFG_VAOR_BYPASS     (1u << 4)
#define VAU_CFG_ENABLE_ALL      (VAU_CFG_VAOR_BYPASS | VAU_CFG_GATE_EN | VAU_CFG_MMU_EN)
#define VAU_FAULT_MASK          0xFFu

/* 256 MiB IOVA window strictly below UMS9230 DRAM (0x80000000) */
#define SCAN_IOVA_BASE          0x30000000u
#define SCAN_IOVA_SIZE          0x10000000u     /* 256 MiB */
#define SCAN_PT_ENTRIES         (SCAN_IOVA_SIZE >> PAGE_SHIFT) /* 65536 */
#define SCAN_PT_BYTES           (SCAN_PT_ENTRIES * sizeof(ULONG)) /* 256 KiB */
#define SCAN_ALLOC_BYTES        (SCAN_PT_BYTES + PAGE_SIZE)       /* +4 KiB fault guard page */
#define SCAN_SLOT_ALIGN         0x00100000u     /* 1 MiB */
#define SCAN_SLOT_BYTES         (A->ScanSlotBytes)
#define SCAN_SLOT_PAGES         (SCAN_SLOT_BYTES >> PAGE_SHIFT)
#define SCAN_SLOT_MAX           0x02000000u     /* 32 MiB */

static __inline void W(MW_ADAPTER *A, ULONG Off, ULONG V)
{
    WRITE_REGISTER_ULONG((volatile ULONG *)(A->VopVa + Off), V);
}

static __inline ULONG R(MW_ADAPTER *A, ULONG Off)
{
    return READ_REGISTER_ULONG((volatile ULONG *)(A->VopVa + Off));
}

static __inline void WritePte(MW_ADAPTER *A, ULONG EntryIdx, ULONG Pfn)
{
    WRITE_REGISTER_ULONG((volatile ULONG *)A->ScanTables + EntryIdx, Pfn);
}

static void Zap(MW_ADAPTER *A)
{
    KeMemoryBarrier();
    if (A->ScanPaging && A->VopVa != NULL) {
        W(A, VAU_UPDATE, 0xFFFFFFFFu);
        KeMemoryBarrier();
    }
}

/* PASSIVE_LEVEL, from MwDisplayStart. Probes UMS9230 DPU r5p0 + IOMMU VAU
 * read-only and prepares the flat page table without altering live scan-out. */
void MwScanStart(MW_ADAPTER *A)
{
    PHYSICAL_ADDRESS lo = {0}, hi, dpu;
    ULONG ver, cfg0, layAddr, layCtrl, laySize, layPitch, mmuVer, mmuCfg;
    ULONG64 fb = (ULONG64)A->Fb.PhysicAddress.QuadPart;
    ULONG protPfn, i;

    A->ScanReady = FALSE;
    A->ScanOn = 0;
    A->ScanPaging = FALSE;
    A->ScanShowing = FALSE;
    A->ScanSetting = FALSE;
    A->VopVa = NULL;
    A->ScanTables = NULL;
    A->Scaled = FALSE;
    A->ScanSlotCount = MW_SCAN_SLOTS;

    if (A->FbVa == NULL || A->FbSize == 0) {
        MwLog(A, L"Fail_DpuScan", 1);
        return;
    }

    dpu.QuadPart = (LONGLONG)DPU_PA;
    A->VopVa = (PUCHAR)MmMapIoSpaceEx(dpu, DPU_SIZE, PAGE_READWRITE | PAGE_NOCACHE);
    if (A->VopVa == NULL) {
        MwLog(A, L"Fail_DpuScan", 2);
        return;
    }

    /* Read-only hardware fingerprint */
    ver      = R(A, DPU_VERSION);
    cfg0     = R(A, DPU_CFG0);
    layAddr  = R(A, DPU_LAY0_ADDR0);
    layCtrl  = R(A, DPU_LAY0_CTRL);
    laySize  = R(A, DPU_LAY0_SIZE);
    layPitch = R(A, DPU_LAY0_PITCH);
    mmuVer   = R(A, VAU_VER);
    mmuCfg   = R(A, VAU_CFG);

    MwLog(A, L"DpuVer", ver);
    MwLog(A, L"DpuCfg0", cfg0);
    MwLog(A, L"DpuLay0Addr", layAddr);
    MwLog(A, L"DpuLay0Ctrl", layCtrl);
    MwLog(A, L"DpuLay0Size", laySize);
    MwLog(A, L"DpuLay0Pitch", layPitch);
    MwLog(A, L"DpuMmuVer", mmuVer);
    MwLog(A, L"DpuMmuCfg", mmuCfg);

    /* Strict hardware invariants before enabling zero-copy scan-out support */
    if (ver == 0 || ver == 0xFFFFFFFFu) {
        MwLog(A, L"Fail_DpuScan", 3);
        goto fail_unmap;
    }
    if (layAddr != A->Fb.PhysicAddress.LowPart || (layCtrl & BIT_DPU_LAY_EN) == 0) {
        MwLog(A, L"Fail_DpuScan", 4);
        goto fail_unmap;
    }
    if ((cfg0 & BIT_DPU_IF_EDPI) != 0) {
        /* Command-mode EDPI needs DPU_RUN per frame; keep copy path */
        MwLog(A, L"Fail_DpuScan", 5);
        goto fail_unmap;
    }
    if (((mmuVer >> 8) & 0xFFu) != 1u) {
        /* Not SPRD_IOMMU_VAU */
        MwLog(A, L"Fail_DpuScan", 6);
        goto fail_unmap;
    }
    if ((mmuCfg & VAU_CFG_MMU_EN) != 0) {
        /* IOMMU already active; do not hijack */
        MwLog(A, L"Fail_DpuScan", 7);
        goto fail_unmap;
    }
    if (fb < (ULONG64)(SCAN_IOVA_BASE + SCAN_IOVA_SIZE) || fb > 0xFFFFFFFFULL) {
        /* Framebuffer must be 32-bit physical outside [0x30000000..0x3FFFFFFF] */
        MwLog(A, L"Fail_DpuScan", 8);
        goto fail_unmap;
    }

    A->ScanSlotBytes = (ULONG)((A->FbSize + SCAN_SLOT_ALIGN - 1) & ~((SIZE_T)SCAN_SLOT_ALIGN - 1));
    if (A->ScanSlotBytes == 0 || A->ScanSlotBytes > SCAN_SLOT_MAX ||
        (ULONG64)A->ScanSlotCount * A->ScanSlotBytes > SCAN_IOVA_SIZE) {
        MwLog(A, L"Fail_DpuScan", 9);
        goto fail_unmap;
    }

    hi.QuadPart = 0xFFFFFFFFLL;
    A->ScanTables = MmAllocateContiguousMemorySpecifyCache(SCAN_ALLOC_BYTES, lo, hi, lo, MmNonCached);
    if (A->ScanTables == NULL) {
        MwLog(A, L"Fail_DpuScan", 10);
        goto fail_unmap;
    }
    A->ScanTablesPa = MmGetPhysicalAddress(A->ScanTables);

    /* Zero guard page + pre-fill all 65536 PTEs with guard PFN using explicit
     * 32-bit MMIO writes (NEVER RtlZeroMemory/memset on ARM64 MmNonCached!). */
    protPfn = (ULONG)((A->ScanTablesPa.QuadPart + SCAN_PT_BYTES) >> PAGE_SHIFT);
    for (i = 0; i < (PAGE_SIZE / sizeof(ULONG)); i++)
        WritePte(A, SCAN_PT_ENTRIES + i, 0);
    for (i = 0; i < SCAN_PT_ENTRIES; i++)
        WritePte(A, i, protPfn);
    KeMemoryBarrier();

    for (i = 0; i < MW_SCAN_SLOTS_MAX; i++)
        A->ScanSlot[i] = NULL;

    A->ScanReady = TRUE;
    MwLog(A, L"DpuScanEligible", 1);
    MwLog(A, L"ScanSlotBytes", A->ScanSlotBytes);

    /* Safe default = 0 until verified live via `m5test scan 1` (or persisted
     * via `m5test scan 5` / ScanOut = 1 in Device Parameters). */
    A->ScanSetting = MwSetting(A, L"ScanOut", 0) != 0;
    MwLog(A, L"ScanOutSetting", A->ScanSetting);
    if (A->ScanSetting) {
        MW_ESCAPE_SCANOUT_DATA d = {0};
        d.Mode = 1;
        MwScanSet(A, &d);
        MwLog(A, L"ScanOutAtStart", d.Status);
    }
    return;

fail_unmap:
    MwLog(A, L"DpuScanEligible", 0);
    MwLog(A, L"ScanOutSetting", 0);
    if (A->VopVa != NULL) {
        MmUnmapIoSpace(A->VopVa, DPU_SIZE);
        A->VopVa = NULL;
    }
}

/* Point DPU Layer 0 back to the physical UEFI framebuffer. Any IRQL. */
void MwScanToFb(MW_ADAPTER *A)
{
    if (!A->ScanReady || !A->ScanShowing || A->VopVa == NULL || A->Hdmi.Busy || A->Hdmi.Hold)
        return;
    W(A, DPU_LAY0_ADDR0, A->Fb.PhysicAddress.LowPart);
    KeMemoryBarrier();
    W(A, DPU_CTRL, BIT_DPU_REG_UPDATE);
    KeMemoryBarrier();
    A->ScanShowing = FALSE;
    A->ScanToFbs++;
}

ULONG MwScanWhy(MW_ADAPTER *A, MW_ALLOCATION *P)
{
    if (!A->ScanOn || !A->ScanPaging)
        return MW_SCAN_WHY_OFF;
    if (P == NULL || P->ScanIova == 0 || !P->Mapped)
        return MW_SCAN_WHY_NOT_MAPPED;
    if (MwFlipDegrees(A, P) != 0)
        return MW_SCAN_WHY_ROTATED;
    if (P->Width != A->Fb.Width || P->Height != A->Fb.Height || P->Pitch != A->Fb.Pitch)
        return MW_SCAN_WHY_SIZE;
    return 0;
}

BOOLEAN MwScanUsable(MW_ADAPTER *A, MW_ALLOCATION *P)
{
    return MwScanWhy(A, P) == 0;
}

/* Periodic fault check from VsyncDpc (every 8th vsync). On any IOMMU fault,
 * immediately returns DPU Layer 0 to the physical UEFI framebuffer and falls
 * back to the fast cached copy path. Any IRQL. */
void MwScanCheck(MW_ADAPTER *A)
{
    ULONG raw, addr;

    if (!A->ScanReady || !A->ScanPaging || !A->ScanOn || A->VopVa == NULL)
        return;
    raw = R(A, VAU_INT_RAW);
    if ((raw & VAU_FAULT_MASK) == 0)
        return;

    addr = R(A, VAU_FAULT_INV_RD);
    if (addr == 0)
        addr = R(A, VAU_FAULT_RD_VA);

    InterlockedExchange(&A->ScanOn, 0);
    MwScanToFb(A);
    W(A, VAU_INT_CLR, VAU_FAULT_MASK);
    W(A, VAU_UPDATE, 0xFFFFFFFFu);
    KeMemoryBarrier();

    A->ScanFaults++;
    A->ScanFaultAddr = addr;
    A->ScanAutoOff++;
}

ULONG MwScanMmuStatus(MW_ADAPTER *A, ULONG Which, ULONG *FaultAddr)
{
    *FaultAddr = 0;
    if (!A->ScanReady || A->VopVa == NULL)
        return 0xFFFFFFFFu;
    if (Which == 0) {
        *FaultAddr = R(A, VAU_FAULT_INV_RD);
        return R(A, VAU_CFG);
    }
    *FaultAddr = R(A, VAU_FAULT_RD_VA);
    return R(A, VAU_INT_RAW);
}

/* On D3/shutdown/restart/bugcheck: point Layer 0 back to physical UEFI FB and
 * disable IOMMU translation cleanly. PASSIVE_LEVEL. */
void MwScanPower(MW_ADAPTER *A, BOOLEAN On)
{
    MW_ESCAPE_SCANOUT_DATA d = {0};

    if (!A->ScanReady)
        return;
    if (!On) {
        if (A->ScanOn || A->ScanPaging) {
            A->ScanResume = A->ScanOn != 0;
            d.Mode = 2;
            MwScanSet(A, &d);
        }
    } else if (A->ScanResume) {
        A->ScanResume = FALSE;
        d.Mode = 1;
        MwScanSet(A, &d);
    }
}

/* Zero-copy hardware flip: two writes to UMS9230 DPU r5p0. Any IRQL. */
BOOLEAN MwScanFlip(MW_ADAPTER *A, MW_ALLOCATION *P)
{
    if (!MwScanUsable(A, P) || A->VopVa == NULL || A->Hdmi.Busy || A->Hdmi.Hold)
        return FALSE;
    W(A, DPU_LAY0_ADDR0, P->ScanIova);
    KeMemoryBarrier();
    W(A, DPU_CTRL, BIT_DPU_REG_UPDATE);
    KeMemoryBarrier();
    A->ScanShowing = TRUE;
    A->ScanFlips++;
    return TRUE;
}

/* Source 1 (HdmiExtend) stubs: UMS9230 panel is single-output internal DSI. */
ULONG MwScan2Why(MW_ADAPTER *A, MW_ALLOCATION *P)
{
    UNREFERENCED_PARAMETER(A);
    UNREFERENCED_PARAMETER(P);
    return MW_SCAN_WHY_OFF;
}

BOOLEAN MwScan2Flip(MW_ADAPTER *A, MW_ALLOCATION *P)
{
    UNREFERENCED_PARAMETER(A);
    UNREFERENCED_PARAMETER(P);
    return FALSE;
}

void MwScan2ToFb(MW_ADAPTER *A)
{
    UNREFERENCED_PARAMETER(A);
}

void MwScanWinToFb(MW_ADAPTER *A, ULONG Mst, ULONG Cfg, ULONG Pa)
{
    UNREFERENCED_PARAMETER(A);
    UNREFERENCED_PARAMETER(Mst);
    UNREFERENCED_PARAMETER(Cfg);
    UNREFERENCED_PARAMETER(Pa);
}

BOOLEAN MwScanScale(MW_ADAPTER *A, UINT Width, UINT Height, UINT How)
{
    UNREFERENCED_PARAMETER(How);
    return Width == A->Fb.Width && Height == A->Fb.Height;
}

void MwScanNativeWindow(MW_ADAPTER *A)
{
    UNREFERENCED_PARAMETER(A);
}

/* Map a native primary allocation's PFNs into a flat 1-level IOMMU VAU slot.
 * Called under MmuLock. */
void MwScanMap(MW_ADAPTER *A, MW_ALLOCATION *P, PPFN_NUMBER Pfn, ULONG Pages)
{
    int s;
    ULONG iova, baseEntry, i;

    if (!A->ScanReady || A->ScanTables == NULL || !(P->Flags & MW_ALLOC_PRIMARY) || Pages > SCAN_SLOT_PAGES)
        return;
    if (P->Width != A->Fb.Width || P->Height != A->Fb.Height || P->Pitch != A->Fb.Pitch) {
        A->ScanMismatch++;
        A->ScanLastW = P->Width;
        A->ScanLastH = P->Height;
        A->ScanLastPitch = P->Pitch;
        return;
    }
    for (s = 0; s < (int)A->ScanSlotCount; s++)
        if (A->ScanSlot[s] == P || A->ScanSlot[s] == NULL)
            break;
    if (s == (int)A->ScanSlotCount) {
        A->ScanNoSlot++;
        return;
    }
    iova = SCAN_IOVA_BASE + (ULONG)s * SCAN_SLOT_BYTES;
    baseEntry = (iova - SCAN_IOVA_BASE) >> PAGE_SHIFT;
    for (i = 0; i < Pages; i++)
        WritePte(A, baseEntry + i, (ULONG)Pfn[i]);
    A->ScanSlot[s] = P;
    Zap(A);
    P->ScanIova = iova;
    A->ScanMaps++;
}

/* Called under MmuLock when a primary is unmapped or freed. */
void MwScanUnmap(MW_ADAPTER *A, MW_ALLOCATION *P)
{
    ULONG iova = P->ScanIova;

    if (!A->ScanReady || iova == 0)
        return;
    P->ScanIova = 0;
    if (A->ScanShowing)
        MwScanToFb(A);
    for (int s = 0; s < (int)A->ScanSlotCount; s++)
        if (A->ScanSlot[s] == P)
            A->ScanSlot[s] = NULL;
}

/* MW_ESCAPE_SCANOUT (m5test scan <mode>). PASSIVE_LEVEL.
 *   1: enable IOMMU VAU + zero-copy DPU scan-out live
 *   0: return Layer 0 to physical UEFI FB (fast cached copy path)
 *   2: as 0, and disable IOMMU VAU translation
 *   5: as 1, and persist ScanOut=1 in registry
 *   4: as 0, and persist ScanOut=0 in registry
 *   other: query status only */
NTSTATUS MwScanSet(MW_ADAPTER *A, MW_ESCAPE_SCANOUT_DATA *D)
{
    if (!A->ScanReady || A->VopVa == NULL || A->ScanTables == NULL) {
        D->Status = 0xFFFFFFFFu;
        return STATUS_SUCCESS;
    }
    if (D->Mode == 4 || D->Mode == 5) {
        MwSetSetting(A, L"ScanOut", D->Mode == 5);
        A->ScanSetting = D->Mode == 5;
        D->Mode = D->Mode == 5 ? 1 : 0;
    }
    ExAcquireFastMutex(&A->MmuLock);
    if (D->Mode == 1) {
        if (!A->ScanPaging) {
            ULONG ptPfn = (ULONG)(A->ScanTablesPa.QuadPart >> PAGE_SHIFT);
            ULONG protPfn = (ULONG)((A->ScanTablesPa.QuadPart + SCAN_PT_BYTES) >> PAGE_SHIFT);
            W(A, VAU_FIRST_PPN, ptPfn);
            W(A, VAU_DEFAULT_PPN_RD, protPfn);
            W(A, VAU_DEFAULT_PPN_WR, protPfn);
            W(A, VAU_FIRST_VPN, SCAN_IOVA_BASE >> PAGE_SHIFT);
            W(A, VAU_VPN_RANGE, SCAN_PT_ENTRIES - 1u);
            W(A, VAU_PT_UPDATE_QOS, 7u);
            W(A, VAU_INT_CLR, VAU_FAULT_MASK);
            W(A, VAU_INT_EN, 0); /* polled in MwScanCheck, no unhandled GIC IRQ */
            KeMemoryBarrier();
            W(A, VAU_CFG, R(A, VAU_CFG) | VAU_CFG_ENABLE_ALL);
            KeMemoryBarrier();
            W(A, VAU_UPDATE, 0xFFFFFFFFu);
            KeMemoryBarrier();
            A->ScanPaging = (R(A, VAU_CFG) & VAU_CFG_MMU_EN) != 0;
        }
        InterlockedExchange(&A->ScanOn, A->ScanPaging ? 1 : 0);
    } else if (D->Mode == 0 || D->Mode == 2) {
        InterlockedExchange(&A->ScanOn, 0);
        MwScanToFb(A);
        if (D->Mode == 2 && A->ScanPaging) {
            LARGE_INTEGER frames;
            frames.QuadPart = -500000LL; /* 50 ms: ensure DPU switched back to A->Fb */
            KeDelayExecutionThread(KernelMode, FALSE, &frames);
            W(A, VAU_CFG, R(A, VAU_CFG) & ~VAU_CFG_MMU_EN);
            KeMemoryBarrier();
            A->ScanPaging = (R(A, VAU_CFG) & VAU_CFG_MMU_EN) != 0;
        }
    }
    D->Status = (A->ScanOn ? 1u : 0) | (A->ScanPaging ? 2u : 0) | (A->ScanShowing ? 4u : 0);
    D->Mmu0Status = R(A, VAU_CFG);
    D->Mmu1Status = R(A, VAU_INT_RAW);
    if ((D->Mmu1Status & VAU_FAULT_MASK) != 0) {
        A->ScanFaults++;
        A->ScanFaultAddr = R(A, VAU_FAULT_INV_RD);
        W(A, VAU_INT_CLR, VAU_FAULT_MASK);
        W(A, VAU_UPDATE, 0xFFFFFFFFu);
    }
    D->Faults = A->ScanFaults;
    D->FaultAddr = A->ScanFaultAddr;
    D->Flips = A->ScanFlips;
    D->Maps = A->ScanMaps;
    D->ToFbs = A->ScanToFbs;
    D->Mismatch = A->ScanMismatch;
    D->NoSlot = A->ScanNoSlot;
    D->FbPa = A->Fb.PhysicAddress.LowPart;
    ExReleaseFastMutex(&A->MmuLock);
    return STATUS_SUCCESS;
}

void MwScanStop(MW_ADAPTER *A)
{
    MW_ESCAPE_SCANOUT_DATA d = {0};

    if (!A->ScanReady)
        return;
    d.Mode = 2;
    MwScanSet(A, &d);
    A->ScanReady = FALSE;
    if (A->VopVa != NULL && !A->ScanPaging) {
        MmUnmapIoSpace(A->VopVa, DPU_SIZE);
        A->VopVa = NULL;
        if (A->ScanTables != NULL) {
            MmFreeContiguousMemory(A->ScanTables);
            A->ScanTables = NULL;
        }
    }
}

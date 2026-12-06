"""Registers the diagnostic build snapshots (0x1519 = 0xC006), in order.

Shared by patch.py (generates the table for diag.S) and peek.py (names the
words it reads back). Only registers whose read has no side effect: no data
registers (USART DR, CAN FIFO, ADC DR), nothing read-to-clear. Word reads;
16-bit registers come back zero-extended.
"""


def _regs():
    r = []
    add = lambda name, addr: r.append((name, addr))
    for n, o in (("CPUID", 0x00), ("ICSR", 0x04), ("VTOR", 0x08), ("AIRCR", 0x0C), ("CCR", 0x14),
                 ("SHCSR", 0x24), ("CFSR", 0x28), ("HFSR", 0x2C)):
        add(f"SCB_{n}", 0xE000ED00 + o)
    add("DBGMCU_IDCODE", 0xE0042000)
    add("DBGMCU_CR", 0xE0042004)
    add("SYST_CSR", 0xE000E010)
    add("SYST_RVR", 0xE000E014)
    for k in range(3):
        add(f"NVIC_ISER{k}", 0xE000E100 + 4 * k)
    for n, o in (("ACR", 0x00), ("SR", 0x0C), ("CR", 0x10), ("OBR", 0x1C), ("WRPR", 0x20)):
        add(f"FLASH_{n}", 0x40022000 + o)
    for n, o in (("CR", 0x00), ("CFGR", 0x04), ("CIR", 0x08), ("AHBENR", 0x14), ("APB2ENR", 0x18),
                 ("APB1ENR", 0x1C), ("BDCR", 0x20), ("CSR", 0x24), ("AHBSTR", 0x28), ("CFGR2", 0x2C)):
        add(f"RCC_{n}", 0x40021000 + o)
    for n, o in (("PR", 0x04), ("RLR", 0x08), ("SR", 0x0C)):
        add(f"IWDG_{n}", 0x40003000 + o)
    add("PWR_CR", 0x40007000)
    add("PWR_CSR", 0x40007004)
    for n, o in (("EVCR", 0x00), ("MAPR", 0x04), ("EXTICR1", 0x08), ("EXTICR2", 0x0C), ("EXTICR3", 0x10),
                 ("EXTICR4", 0x14), ("MAPR2", 0x1C)):
        add(f"AFIO_{n}", 0x40010000 + o)
    for n, o in (("IMR", 0x00), ("EMR", 0x04), ("RTSR", 0x08), ("FTSR", 0x0C)):
        add(f"EXTI_{n}", 0x40010400 + o)
    for k, p in enumerate("ABCDE"):
        for n, o in (("CRL", 0x00), ("CRH", 0x04), ("IDR", 0x08), ("ODR", 0x0C)):
            add(f"GPIO{p}_{n}", 0x40010800 + 0x400 * k + o)
    for can, base in (("CAN1", 0x40006400), ("CAN2", 0x40006800)):
        for n, o in (("MCR", 0x00), ("MSR", 0x04), ("ESR", 0x18), ("BTR", 0x1C)):
            add(f"{can}_{n}", base + o)
        # The filter block: real in CAN1 only (RM0008); CAN2's copy shows
        # what the chip returns there (see src/comms/can/pylon.rs can2_accept_all).
        for n, o in (("FMR", 0x200), ("FM1R", 0x204), ("FS1R", 0x20C), ("FFA1R", 0x214), ("FA1R", 0x21C)):
            add(f"{can}_{n}", base + o)
    for bank in (0, 14):
        add(f"CAN1_F{bank}R1", 0x40006640 + 8 * bank)
        add(f"CAN1_F{bank}R2", 0x40006644 + 8 * bank)
    for u, base in (("USART1", 0x40013800), ("USART2", 0x40004400), ("USART3", 0x40004800),
                    ("UART4", 0x40004C00), ("UART5", 0x40005000)):
        add(f"{u}_BRR", base + 0x08)
        add(f"{u}_CR1", base + 0x0C)
    for n, o in (("CR1", 0x00), ("PSC", 0x28), ("ARR", 0x2C)):
        add(f"TIM2_{n}", 0x40000000 + o)
    for n, o in (("CR1", 0x04), ("CR2", 0x08), ("SMPR1", 0x0C), ("SMPR2", 0x10), ("SQR1", 0x2C),
                 ("SQR2", 0x30), ("SQR3", 0x34)):
        add(f"ADC1_{n}", 0x40012400 + o)
    for k in range(7):
        add(f"DMA1_CCR{k + 1}", 0x40020008 + 20 * k)
    for k in range(5):
        add(f"DMA2_CCR{k + 1}", 0x40020408 + 20 * k)
    for n, o in (("RTCCR", 0x2C), ("CR", 0x30), ("CSR", 0x34)):
        add(f"BKP_{n}", 0x40006C00 + o)
    for k in range(1, 43):
        add(f"BKP_DR{k}", 0x40006C04 + 4 * (k - 1) if k <= 10 else 0x40006C40 + 4 * (k - 11))
    add("FLASH_SIZE_KB", 0x1FFFF7E0)
    for k in range(3):
        add(f"UID{k}", 0x1FFFF7E8 + 4 * k)
    return r


REGS = _regs()

# RAM the diagnostic build uses, and what it seeds (0x1519 = 0xA55B). All
# above C's RAM (V1.5D: 0x20000000-0x20004BB8, stack top 0x20004BB8) and
# below the bootloader mailbox at 0x2000FFE0 ("fixed", V1.5D 0x08010070).
STATE = 0x2000F000
SNAP = 0x2000F100
SEED_LO, SEED_HI, SEED_STEP = 0x20004C00, 0x2000F000, 0x100
SEED_TAG = 0x5EED0000  # word at a: SEED_TAG | (a >> 8) & 0xFFFF
BKP_TAG = 0xA500  # BKP_DRn: BKP_TAG | n

# 0x1519 = 0xC000 + index selects the read window (FC04 0x8000 + word offset).
WINDOWS = [
    ("flash0", 0x08000000, 0x10000),
    ("flash1", 0x08010000, 0x10000),
    ("flash2", 0x08020000, 0x10000),
    ("flash3", 0x08030000, 0x10000),
    ("sysmem", 0x1FFFB000, 0x4810),  # ROM bootloader, device info, option bytes
    ("ram", 0x20000000, 0x10000),
    ("regs", SNAP, 4 * len(REGS)),  # snapshot taken when selected
]

assert SNAP + 4 * len(REGS) <= 0x2000FFE0

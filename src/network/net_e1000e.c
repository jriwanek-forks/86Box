/*
 * 86Box    A hypervisor and IBM PC system emulator that specializes in
 *          running old operating systems and software designed for IBM
 *          PC systems and compatibles from 1981 through fairly recent
 *          system designs based on the PCI bus.
 *
 *          This file is part of the 86Box distribution.
 *
 *          Intel PRO/1000 CT Desktop (82574L) Gigabit Ethernet NIC
 *          emulation (E1000E family).
 *
 *          Based on the QEMU e1000e implementation and Intel 82574
 *          GbE Controller Family Datasheet.
 *
 * Authors: Dmitry Fleytman (QEMU original),
 *          Leonid Bloch (QEMU original),
 *          Cacodemon345 (86Box port),
 *
 *          Copyright 2015-2024 QEMU contributors.
 *          Copyright 2024 Cacodemon345.
 */
#include <stdarg.h>
#include <stdint.h>
#include <stdlib.h>
#include <stdbool.h>
#include <string.h>
#include <stdio.h>
#include <time.h>
#define HAVE_STDARG_H
#include <86box/86box.h>
#include <86box/timer.h>
#include <86box/pci.h>
#include <86box/random.h>
#include <86box/io.h>
#include <86box/mem.h>
#include <86box/dma.h>
#include <86box/device.h>
#include <86box/thread.h>
#include <86box/network.h>
#include <86box/nvr.h>
#include "cpu.h"
#include <86box/plat_unused.h>
#include <86box/bswap.h>

/* Debug logging */
#ifdef ENABLE_E1000E_LOG
int e1000e_do_log = ENABLE_E1000E_LOG;

static void
e1000e_log(const char *fmt, ...)
{
    va_list ap;
    if (e1000e_do_log) {
        va_start(ap, fmt);
        pclog_ex(fmt, ap);
        va_end(ap);
    }
}
#else
#    define e1000e_log(fmt, ...)
#endif

/* PCI IDs */
#define E1000E_VENDOR_ID      0x8086
#define E1000E_DEV_ID_82574L  0x10D3

/* BAR sizes */
#define E1000E_MMIO_SIZE    0x20000   /* 128 KiB - BAR0 */
#define E1000E_FLASH_SIZE   0x20000   /* 128 KiB - BAR1 (dummy) */
#define E1000E_IOPORT_SIZE  32        /* 32 bytes - BAR2 */
#define E1000E_MSIX_SIZE    0x4000    /* 16 KiB - BAR3 (dummy) */

/* Register space */
#define E1000E_MAC_REG_COUNT 0x8000
#define E1000E_EEPROM_SIZE   64
#define E1000E_NUM_QUEUES    2

/* PHY: paged (7 pages x 32 regs) */
#define E1000E_PHY_PAGES     7
#define E1000E_PHY_PAGE_SIZE 32

/* TX data buffer */
#define E1000E_TX_DATA_SIZE  0x10000

/* Ethernet */
#define ETH_ALEN     6
#define ETH_HLEN     14
#define ETH_ZLEN     60
#define ETH_FCS_LEN  4
#define ETH_MAX_PKT  1518
#define ETH_P_VLAN   0x8100

/*
 * ========================================================================
 *  Register offsets (DWORD-indexed, offset >> 2)
 * ========================================================================
 */
#define CTRL     (0x00000 >> 2)
#define CTRL_DUP (0x00004 >> 2)
#define STATUS   (0x00008 >> 2)
#define EECD     (0x00010 >> 2)
#define EERD     (0x00014 >> 2)
#define EEWR     (0x12018 >> 2)
#define CTRL_EXT (0x00018 >> 2)
#define FLA      (0x0001C >> 2)
#define MDIC     (0x00020 >> 2)
#define FCAL     (0x00028 >> 2)
#define FCAH     (0x0002C >> 2)
#define FCT      (0x00030 >> 2)
#define VET      (0x00038 >> 2)
#define ICR      (0x000C0 >> 2)
#define ITR      (0x000C4 >> 2)
#define ICS      (0x000C8 >> 2)
#define IMS      (0x000D0 >> 2)
#define IMC      (0x000D8 >> 2)
#define EIAC     (0x000DC >> 2)
#define IAM      (0x000E0 >> 2)
#define IVAR     (0x000E4 >> 2)
#define RCTL     (0x00100 >> 2)
#define TCTL     (0x00400 >> 2)
#define TIPG     (0x00410 >> 2)
#define AIT      (0x00458 >> 2)
#define LEDCTL   (0x00E00 >> 2)
#define EXTCNF_CTRL (0x00F00 >> 2)
#define EXTCNF_SIZE (0x00F08 >> 2)
#define POEMB    (0x00F10 >> 2)
#define PBA      (0x01000 >> 2)
#define PBS      (0x01008 >> 2)
#define EEMNGCTL (0x01010 >> 2)
#define EEMNGDATA (0x01014 >> 2)
#define FCRTL    (0x02160 >> 2)
#define FCRTH    (0x02168 >> 2)
#define PSRCTL   (0x02170 >> 2)
#define RDFH     (0x02410 >> 2)
#define RDFT     (0x02418 >> 2)
#define RDFHS    (0x02420 >> 2)
#define RDFTS    (0x02428 >> 2)
#define RDFPC    (0x02430 >> 2)

/* RX queue 0 */
#define RDBAL0   (0x02800 >> 2)
#define RDBAH0   (0x02804 >> 2)
#define RDLEN0   (0x02808 >> 2)
#define RDH0     (0x02810 >> 2)
#define RDT0     (0x02818 >> 2)
#define RDTR     (0x02820 >> 2)
#define RXDCTL0  (0x02828 >> 2)
#define RADV     (0x0282C >> 2)

/* RX queue 1 */
#define RDBAL1   (0x02900 >> 2)
#define RDBAH1   (0x02904 >> 2)
#define RDLEN1   (0x02908 >> 2)
#define RDH1     (0x02910 >> 2)
#define RDT1     (0x02918 >> 2)
#define RXDCTL1  (0x02928 >> 2)

/* RX ACK interrupt delay */
#define RAID     (0x02C00 >> 2)

#define TDFH     (0x03410 >> 2)
#define TDFT     (0x03418 >> 2)
#define TDFHS    (0x03420 >> 2)
#define TDFTS    (0x03428 >> 2)
#define TDFPC    (0x03430 >> 2)

/* TX queue 0 */
#define TDBAL0   (0x03800 >> 2)
#define TDBAH0   (0x03804 >> 2)
#define TDLEN0   (0x03808 >> 2)
#define TDH0     (0x03810 >> 2)
#define TDT0     (0x03818 >> 2)
#define TIDV     (0x03820 >> 2)
#define TXDCTL0  (0x03828 >> 2)
#define TADV     (0x0382C >> 2)
#define TARC0    (0x03840 >> 2)

/* TX queue 1 */
#define TDBAL1   (0x03900 >> 2)
#define TDBAH1   (0x03904 >> 2)
#define TDLEN1   (0x03908 >> 2)
#define TDH1     (0x03910 >> 2)
#define TDT1     (0x03918 >> 2)
#define TXDCTL1  (0x03928 >> 2)
#define TARC1    (0x03940 >> 2)

/* Statistics */
#define CRCERRS  (0x04000 >> 2)
#define ALGNERRC (0x04004 >> 2)
#define SYMERRS  (0x04008 >> 2)
#define RXERRC   (0x0400C >> 2)
#define MPC      (0x04010 >> 2)
#define SCC      (0x04014 >> 2)
#define ECOL     (0x04018 >> 2)
#define MCC      (0x0401C >> 2)
#define LATECOL  (0x04020 >> 2)
#define COLC     (0x04028 >> 2)
#define DC       (0x04030 >> 2)
#define TNCRS    (0x04034 >> 2)
#define SEQEC    (0x04038 >> 2)
#define CEXTERR  (0x0403C >> 2)
#define RLEC     (0x04040 >> 2)
#define XONRXC   (0x04048 >> 2)
#define XONTXC   (0x0404C >> 2)
#define XOFFRXC  (0x04050 >> 2)
#define XOFFTXC  (0x04054 >> 2)
#define FCRUC    (0x04058 >> 2)
#define PRC64    (0x0405C >> 2)
#define PRC127   (0x04060 >> 2)
#define PRC255   (0x04064 >> 2)
#define PRC511   (0x04068 >> 2)
#define PRC1023  (0x0406C >> 2)
#define PRC1522  (0x04070 >> 2)
#define GPRC     (0x04074 >> 2)
#define BPRC     (0x04078 >> 2)
#define MPRC     (0x0407C >> 2)
#define GPTC     (0x04080 >> 2)
#define GORCL    (0x04088 >> 2)
#define GORCH    (0x0408C >> 2)
#define GOTCL    (0x04090 >> 2)
#define GOTCH    (0x04094 >> 2)
#define RNBC     (0x040A0 >> 2)
#define RUC      (0x040A4 >> 2)
#define RFC      (0x040A8 >> 2)
#define ROC      (0x040AC >> 2)
#define RJC      (0x040B0 >> 2)
#define MGTPRC   (0x040B4 >> 2)
#define MGTPDC   (0x040B8 >> 2)
#define MGTPTC   (0x040BC >> 2)
#define TORL     (0x040C0 >> 2)
#define TORH     (0x040C4 >> 2)
#define TOTL     (0x040C8 >> 2)
#define TOTH     (0x040CC >> 2)
#define TPR      (0x040D0 >> 2)
#define TPT      (0x040D4 >> 2)
#define PTC64    (0x040D8 >> 2)
#define PTC127   (0x040DC >> 2)
#define PTC255   (0x040E0 >> 2)
#define PTC511   (0x040E4 >> 2)
#define PTC1023  (0x040E8 >> 2)
#define PTC1522  (0x040EC >> 2)
#define MPTC     (0x040F0 >> 2)
#define BPTC     (0x040F4 >> 2)
#define TSCTC    (0x040F8 >> 2)
#define TSCTFC   (0x040FC >> 2)

/* Receive filter / checksum */
#define RFCTL    (0x05008 >> 2)
#define RXCSUM   (0x05000 >> 2)
#define MTA      (0x05200 >> 2)
#define RA       (0x05400 >> 2)
#define VFTA     (0x05600 >> 2)

/* Wake-up */
#define WUC      (0x05800 >> 2)
#define WUFC     (0x05808 >> 2)
#define WUS      (0x05810 >> 2)
#define MANC     (0x05820 >> 2)
#define MRQC     (0x05818 >> 2)
#define IPAV     (0x05838 >> 2)
#define IP4AT    (0x05840 >> 2)
#define IP6AT    (0x05880 >> 2)
#define WUPM     (0x05A00 >> 2)

/* Software / PCIe */
#define GCR      (0x05B00 >> 2)
#define GCR2     (0x05B64 >> 2)
#define SWSM     (0x05B50 >> 2)
#define FWSM     (0x05B54 >> 2)
#define FACTPS   (0x05B30 >> 2)
#define PBACLR   (0x05B68 >> 2)

/* RSS */
#define RETA     (0x05C00 >> 2)
#define RSSRK    (0x05C80 >> 2)

/* Flexible Filters */
#define FFLT     (0x05028 >> 2)
#define FFMT     (0x09000 >> 2)
#define FFVT     (0x09400 >> 2)

/* PBM */
#define PBM      (0x10000 >> 2)

/*
 * ========================================================================
 *  Register bit definitions
 * ========================================================================
 */

/* CTRL */
#define E1000E_CTRL_FD        0x00000001
#define E1000E_CTRL_LRST      0x00000008
#define E1000E_CTRL_ASDE      0x00000020
#define E1000E_CTRL_SLU       0x00000040
#define E1000E_CTRL_ILOS      0x00000080
#define E1000E_CTRL_SPD_1000  0x00000200
#define E1000E_CTRL_FRCSPD    0x00000800
#define E1000E_CTRL_FRCDPX    0x00001000
#define E1000E_CTRL_ADVD3WUC  0x00100000
#define E1000E_CTRL_SWDPIN0   0x00040000
#define E1000E_CTRL_SWDPIN2   0x00100000
#define E1000E_CTRL_RST       0x04000000
#define E1000E_CTRL_RFCE      0x08000000
#define E1000E_CTRL_TFCE      0x10000000
#define E1000E_CTRL_VME       0x40000000
#define E1000E_CTRL_PHY_RST   0x80000000

/* STATUS */
#define E1000E_STATUS_FD           0x00000001
#define E1000E_STATUS_LU           0x00000002
#define E1000E_STATUS_SPEED_10     0x00000000
#define E1000E_STATUS_SPEED_100    0x00000040
#define E1000E_STATUS_SPEED_1000   0x00000080
#define E1000E_STATUS_ASDV_1000    (2 << 8)
#define E1000E_STATUS_MTXCKOK      (1 << 10)
#define E1000E_STATUS_PHYRA        0x00000400
#define E1000E_STATUS_GIO_MASTER_ENABLE 0x00080000

/* CTRL_EXT */
#define E1000E_CTRL_EXT_ASDCHK    0x00001000
#define E1000E_CTRL_EXT_EE_RST    0x00002000
#define E1000E_CTRL_EXT_LINK_EN   0x00010000
#define E1000E_CTRL_EXT_DRV_LOAD  0x10000000
#define E1000E_CTRL_EXT_IAME      0x08000000
#define E1000E_CTRL_EXT_INT_TIMERS_CLEAR_ENA 0x20000000
#define E1000E_CTRL_EXT_PBA_CLR   0x80000000

/* EECD (read-only bits for 82574L) */
#define E1000E_EECD_PRES     0x00000100
#define E1000E_EECD_AUTO_RD  0x00000200
#define E1000E_EECD_SIZE_EX  0x00007800

/* EERD/EEWR (register-based EEPROM access) */
#define E1000E_EERW_START     0x00000001
#define E1000E_EERW_DONE      0x00000002
#define E1000E_EERW_ADDR_SHIFT 2
#define E1000E_EERW_ADDR_MASK  0x3FFF
#define E1000E_EERW_DATA_SHIFT 16
#define E1000E_EERW_DATA_MASK  0xFFFF

/* MDIC */
#define E1000E_MDIC_DATA_MASK  0x0000FFFF
#define E1000E_MDIC_REG_MASK   0x001F0000
#define E1000E_MDIC_REG_SHIFT  16
#define E1000E_MDIC_PHY_MASK   0x03E00000
#define E1000E_MDIC_PHY_SHIFT  21
#define E1000E_MDIC_OP_WRITE   0x04000000
#define E1000E_MDIC_OP_READ    0x08000000
#define E1000E_MDIC_READY      0x10000000
#define E1000E_MDIC_INT_EN     0x20000000
#define E1000E_MDIC_ERROR      0x40000000

/* ICR (Interrupt Cause) */
#define E1000E_ICR_TXDW      0x00000001
#define E1000E_ICR_TXQE      0x00000002
#define E1000E_ICR_LSC       0x00000004
#define E1000E_ICR_RXSEQ     0x00000008
#define E1000E_ICR_RXDMT0    0x00000010
#define E1000E_ICR_RXO       0x00000040
#define E1000E_ICR_RXT0      0x00000080
#define E1000E_ICR_MDAC      0x00000200
#define E1000E_ICR_SRPD      0x00010000
#define E1000E_ICR_ACK       0x00020000
#define E1000E_ICR_RXQ0      0x00100000
#define E1000E_ICR_RXQ1      0x00200000
#define E1000E_ICR_TXQ0      0x00400000
#define E1000E_ICR_TXQ1      0x00800000
#define E1000E_ICR_OTHER     0x01000000
#define E1000E_ICR_ASSERTED  0x80000000

/* RCTL */
#define E1000E_RCTL_EN        0x00000002
#define E1000E_RCTL_SBP       0x00000004
#define E1000E_RCTL_UPE       0x00000008
#define E1000E_RCTL_MPE       0x00000010
#define E1000E_RCTL_LPE       0x00000020
#define E1000E_RCTL_LBM_MAC   0x00000040
#define E1000E_RCTL_RDMTS_HALF  0x00000000
#define E1000E_RCTL_MO_SHIFT  12
#define E1000E_RCTL_BAM       0x00008000
#define E1000E_RCTL_SZ_2048   0x00000000
#define E1000E_RCTL_SZ_1024   0x00010000
#define E1000E_RCTL_SZ_512    0x00020000
#define E1000E_RCTL_SZ_256    0x00030000
#define E1000E_RCTL_VFE       0x00040000
#define E1000E_RCTL_BSEX      0x02000000
#define E1000E_RCTL_SECRC     0x04000000
#define E1000E_RCTL_DTYP_PS   0x04000000  /* DTYP bit for Packet Split */

/* RFCTL */
#define E1000E_RFCTL_EXTEN    0x00008000

/* TCTL */
#define E1000E_TCTL_EN   0x00000002
#define E1000E_TCTL_PSP  0x00000008

/* TARC enable */
#define E1000E_TARC_ENABLE  (1 << 10)

/* TX descriptor bits */
#define E1000E_TXD_DTYP_D    0x00100000
#define E1000E_TXD_CMD_EOP   0x01000000
#define E1000E_TXD_CMD_IFCS  0x02000000
#define E1000E_TXD_CMD_RS    0x08000000
#define E1000E_TXD_CMD_RPS   0x10000000
#define E1000E_TXD_CMD_DEXT  0x20000000
#define E1000E_TXD_CMD_VLE   0x40000000
#define E1000E_TXD_CMD_IDE   0x80000000
#define E1000E_TXD_CMD_TSE   0x04000000
#define E1000E_TXD_STAT_DD   0x00000001
#define E1000E_TXD_STAT_EC   0x00000002
#define E1000E_TXD_STAT_LC   0x00000004
#define E1000E_TXD_STAT_TU   0x00000008
#define E1000E_TXD_POPTS_IXSM 0x01
#define E1000E_TXD_POPTS_TXSM 0x02

/* RX descriptor status */
#define E1000E_RXD_STAT_DD    0x01
#define E1000E_RXD_STAT_EOP   0x02
#define E1000E_RXD_STAT_IXSM  0x04
#define E1000E_RXD_STAT_VP    0x08

/* RA High valid */
#define E1000E_RAH_AV 0x80000000

/* PHY registers (standard MII) */
#define MII_BMCR       0x00
#define MII_BMSR       0x01
#define MII_PHYID1     0x02
#define MII_PHYID2     0x03
#define MII_ANAR       0x04
#define MII_ANLPAR     0x05
#define MII_ANER       0x06
#define MII_ANNP       0x07
#define MII_ANLPRNP    0x08
#define MII_CTRL1000   0x09
#define MII_STAT1000   0x0A
#define MII_EXTSTAT    0x0F
#define PHY_PAGE       22   /* Page select register */

/* PHY page 0 extended registers */
#define PHY_COPPER_CTRL1       16
#define PHY_COPPER_STAT1       17
#define PHY_COPPER_INT_ENABLE  18
#define PHY_COPPER_CTRL3       19
#define PHY_RX_ERR_CNTR        21
#define PHY_OEM_BITS           25
#define PHY_COPPER_CTRL2       26
#define PHY_COPPER_STAT2       27
#define PHY_BIAS_1             29
#define PHY_BIAS_2             30

/* MII BMCR bits */
#define MII_BMCR_SPEED1000  0x0040
#define MII_BMCR_SPEED100   0x2000
#define MII_BMCR_FD         0x0100
#define MII_BMCR_AUTOEN     0x1000
#define MII_BMCR_ANRESTART  0x0200
#define MII_BMCR_RESET      0x8000
#define MII_BMCR_LOOPBACK   0x4000

/* MII BMSR bits */
#define MII_BMSR_EXTCAP     0x0001
#define MII_BMSR_LINK_ST    0x0004
#define MII_BMSR_AUTONEG    0x0008
#define MII_BMSR_AN_COMP    0x0020
#define MII_BMSR_MFPS       0x0040
#define MII_BMSR_EXTSTAT    0x0100
#define MII_BMSR_10T_HD     0x0800
#define MII_BMSR_10T_FD     0x1000
#define MII_BMSR_100TX_HD   0x2000
#define MII_BMSR_100TX_FD   0x4000

/* MII ANAR/ANLPAR */
#define MII_ANAR_CSMACD     0x0001
#define MII_ANAR_10         0x0020
#define MII_ANAR_10FD       0x0040
#define MII_ANAR_TX         0x0080
#define MII_ANAR_TXFD       0x0100
#define MII_ANAR_PAUSE      0x0400
#define MII_ANAR_PAUSE_ASYM 0x0800
#define MII_ANLPAR_10       0x0020
#define MII_ANLPAR_10FD     0x0040
#define MII_ANLPAR_TX       0x0080
#define MII_ANLPAR_TXFD     0x0100

/* MII 1000BASE-T */
#define MII_CTRL1000_FULL    0x0200
#define MII_CTRL1000_PORT    0x0400
#define MII_CTRL1000_MASTER  0x0800
#define MII_STAT1000_HALF    0x0400
#define MII_STAT1000_FULL    0x0800
#define MII_STAT1000_ROK     0x2000
#define MII_STAT1000_LOK     0x4000

/* PHY ID2 for 82574 */
#define E1000E_PHY_ID2_82574  0x0CC0

/* MANC */
#define E1000E_MANC_EN_MNG2HOST 0x00200000
#define E1000E_MANC_RCV_TCO_EN  0x00020000
#define E1000E_MANC_ARP_EN      0x00002000
#define E1000E_MANC_0298_EN     0x00000200
#define E1000E_MANC_RMCP_EN     0x00000100

/* Table sizes */
#define E1000E_MC_TBL_SIZE          128
#define E1000E_VLAN_FILTER_TBL_SIZE 128

/* EEPROM */
#define EEPROM_SUM 0xBABA

/*
 * ========================================================================
 *  Descriptor structures
 * ========================================================================
 */

/* Legacy TX descriptor (same as E1000) */
struct e1000e_tx_desc {
    uint64_t buffer_addr;
    union {
        uint32_t data;
        struct {
            uint16_t length;
            uint8_t  cso;
            uint8_t  cmd;
        } flags;
    } lower;
    union {
        uint32_t data;
        struct {
            uint8_t  status;
            uint8_t  css;
            uint16_t special;
        } fields;
    } upper;
};

/* Context TX descriptor */
struct e1000e_context_desc {
    union {
        uint32_t ip_config;
        struct {
            uint8_t ipcss;
            uint8_t ipcso;
            uint16_t ipcse;
        } ip_fields;
    } lower_setup;
    union {
        uint32_t tcp_config;
        struct {
            uint8_t tucss;
            uint8_t tucso;
            uint16_t tucse;
        } tcp_fields;
    } upper_setup;
    uint32_t cmd_and_length;
    union {
        uint32_t data;
        struct {
            uint8_t  status;
            uint8_t  hdr_len;
            uint16_t mss;
        } fields;
    } tcp_seg_setup;
};

/* Legacy RX descriptor */
struct e1000e_rx_desc {
    uint64_t buffer_addr;
    uint16_t length;
    uint16_t csum;
    uint8_t  status;
    uint8_t  errors;
    uint16_t special;
};

/* TX offload context */
typedef struct e1000e_txd_props {
    uint8_t  ipcss;
    uint8_t  ipcso;
    uint16_t ipcse;
    uint8_t  tucss;
    uint8_t  tucso;
    uint16_t tucse;
    uint32_t paylen;
    uint8_t  hdr_len;
    uint16_t mss;
    int8_t   ip;
    int8_t   tcp;
} e1000e_txd_props;

/* TX queue state */
typedef struct e1000e_tx_state {
    unsigned char header[256];
    unsigned char vlan_header[4];
    unsigned char vlan[4];
    unsigned char data[E1000E_TX_DATA_SIZE];
    uint16_t      size;
    unsigned char vlan_needed;
    unsigned char sum_needed;
    bool          cptse;
    e1000e_txd_props props;
    e1000e_txd_props tso_props;
    uint16_t      tso_frames;
    bool          busy;
} e1000e_tx_state;

/*
 * ========================================================================
 *  Device state
 * ========================================================================
 */
typedef struct E1000EState {
    /* PCI */
    uint8_t       pci_conf[256];
    uint8_t       pci_slot;
    int           irq_state;
    mem_mapping_t bar_mem;       /* BAR0 - MMIO 128KB */
    mem_mapping_t bar_flash;     /* BAR1 - Flash 128KB (dummy) */
    mem_mapping_t bar_msix;      /* BAR3 - MSI-X 16KB (dummy) */
    uint32_t      mem_base;
    uint32_t      flash_base;
    uint16_t      io_base;
    uint32_t      msix_base;
    uint32_t      ioaddr;        /* I/O BAR indirect address */

    /* Instance */
    int           inst;

    /* MAC register file */
    uint32_t      mac_reg[E1000E_MAC_REG_COUNT];

    /* PHY registers: 7-page, 32 regs each */
    uint16_t      phy_reg[E1000E_PHY_PAGES][E1000E_PHY_PAGE_SIZE];
    uint8_t       phy_page;

    /* EEPROM (register-based) */
    uint16_t      eeprom_data[E1000E_EEPROM_SIZE];

    /* RX state */
    uint32_t      rxbuf_size;
    uint32_t      rxbuf_min_shift;
    bool          use_extended_rx_desc;

    /* TX state - 2 queues */
    e1000e_tx_state tx[E1000E_NUM_QUEUES];

    /* Interrupt mitigation */
    pc_timer_t    mit_timer;
    bool          mit_timer_on;
    bool          mit_irq_level;
    uint32_t      mit_ide;
    uint32_t      itr_guest_value;

    /* Autoneg timer */
    pc_timer_t    autoneg_timer;

    /* Network */
    netcard_t    *nic;
    uint8_t       mac_addr[6];

    /* PCI timer */
    pc_timer_t    pci_timer;
} E1000EState;

/*
 * ========================================================================
 *  PHY register init (page 0)
 * ========================================================================
 */
static const uint16_t phy_reg_init_page0[E1000E_PHY_PAGE_SIZE] = {
    [MII_BMCR] = MII_BMCR_SPEED1000 | MII_BMCR_FD | MII_BMCR_AUTOEN,
    [MII_BMSR] = MII_BMSR_EXTCAP | MII_BMSR_LINK_ST | MII_BMSR_AUTONEG |
                 MII_BMSR_MFPS | MII_BMSR_EXTSTAT |
                 MII_BMSR_10T_HD | MII_BMSR_10T_FD |
                 MII_BMSR_100TX_HD | MII_BMSR_100TX_FD,
    [MII_PHYID1] = 0x0141,
    [MII_PHYID2] = E1000E_PHY_ID2_82574,
    [MII_ANAR] = MII_ANAR_CSMACD | MII_ANAR_10 | MII_ANAR_10FD |
                 MII_ANAR_TX | MII_ANAR_TXFD |
                 MII_ANAR_PAUSE | MII_ANAR_PAUSE_ASYM,
    [MII_ANLPAR] = MII_ANLPAR_10 | MII_ANLPAR_10FD |
                   MII_ANLPAR_TX | MII_ANLPAR_TXFD,
    [MII_CTRL1000] = MII_CTRL1000_FULL | MII_CTRL1000_PORT | MII_CTRL1000_MASTER,
    [MII_STAT1000] = MII_STAT1000_HALF | MII_STAT1000_FULL |
                     MII_STAT1000_ROK | MII_STAT1000_LOK,
    [PHY_COPPER_CTRL1] = 0x0360,
    [PHY_COPPER_STAT1] = 0xAC00,
};

/*
 * ========================================================================
 *  MAC register init values
 * ========================================================================
 */
static const uint32_t mac_reg_init[] = {
    [PBA]    = 0x00140014,
    [PBS]    = 0x00140014,
    [LEDCTL] = 0x602,
    [CTRL]   = E1000E_CTRL_FD | E1000E_CTRL_SWDPIN2 | E1000E_CTRL_SWDPIN0 |
               E1000E_CTRL_SPD_1000 | E1000E_CTRL_SLU | E1000E_CTRL_ADVD3WUC,
    [STATUS] = 0x80000000 | E1000E_STATUS_GIO_MASTER_ENABLE |
               E1000E_STATUS_ASDV_1000 | E1000E_STATUS_MTXCKOK |
               E1000E_STATUS_SPEED_1000 | E1000E_STATUS_FD |
               E1000E_STATUS_LU,
    [MANC]   = E1000E_MANC_EN_MNG2HOST | E1000E_MANC_RCV_TCO_EN |
               E1000E_MANC_ARP_EN | E1000E_MANC_0298_EN |
               E1000E_MANC_RMCP_EN,
    [TARC0]  = 3 | E1000E_TARC_ENABLE,
    [TARC1]  = 3 | E1000E_TARC_ENABLE,
    [EECD]   = E1000E_EECD_PRES | E1000E_EECD_AUTO_RD,
};

/*
 * ========================================================================
 *  EEPROM template (82574L)
 * ========================================================================
 */
static const uint16_t e1000e_eeprom_template[E1000E_EEPROM_SIZE] = {
    0x0000, 0x0000, 0x0000, 0x0420, 0xF746, 0x2010, 0xFFFF, 0xFFFF,
    0x0000, 0x0000, 0x026B, 0x0000, 0x8086, 0x0000, 0x0000, 0x8058,
    0x0000, 0x2001, 0x7E7C, 0xFFFF, 0x1000, 0x00C8, 0x0000, 0x2704,
    0x6CC9, 0x3150, 0x070E, 0x460B, 0x2D84, 0x0100, 0xF000, 0x0706,
    0x6000, 0x0080, 0x0F04, 0x7FFF, 0x4F01, 0xC600, 0x0000, 0x20FF,
    0x0028, 0x0003, 0x0000, 0x0000, 0x0000, 0x0003, 0x0000, 0xFFFF,
    0x0100, 0xC000, 0x121C, 0xC007, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF,
    0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0x0000, 0x0120, 0xFFFF, 0x0000,
};

/*
 * ========================================================================
 *  PHY anypage register flags
 *  Registers that are accessible regardless of the current PHY page
 * ========================================================================
 */
static const bool phy_anypage[E1000E_PHY_PAGE_SIZE] = {
    [MII_BMCR] = true, [MII_BMSR] = true, [MII_PHYID1] = true,
    [MII_PHYID2] = true, [MII_ANAR] = true, [MII_ANLPAR] = true,
    [MII_ANER] = true, [MII_ANNP] = true, [MII_ANLPRNP] = true,
    [MII_CTRL1000] = true, [MII_STAT1000] = true, [MII_EXTSTAT] = true,
    [PHY_PAGE] = true,
};

/*
 * ========================================================================
 *  Forward declarations
 * ========================================================================
 */
static void e1000e_set_ics(E1000EState *s, uint32_t val);
static void e1000e_start_xmit(E1000EState *s, int queue);
static int  e1000e_do_receive(void *priv, uint8_t *buf, int size_);

/*
 * ========================================================================
 *  Interrupt handling
 * ========================================================================
 */
static void
e1000e_set_interrupt_cause(E1000EState *s, uint32_t val)
{
    uint32_t pending_ints;
    uint32_t mit_delay;

    s->mac_reg[ICR] = val;
    /* Set ASSERTED if any bit is set */
    if (val)
        s->mac_reg[ICR] |= E1000E_ICR_ASSERTED;
    else
        s->mac_reg[ICR] &= ~E1000E_ICR_ASSERTED;

    s->mac_reg[ICS] = s->mac_reg[ICR];

    pending_ints = s->mac_reg[IMS] & s->mac_reg[ICR];

    if (!s->mit_irq_level && pending_ints) {
        if (s->mit_timer_on)
            return;

        mit_delay = 0;

        /* ITR throttle */
        uint32_t itr_val = s->itr_guest_value;
        if (itr_val < 500 && itr_val > 0)
            itr_val = 500;
        if (itr_val > 0 && (mit_delay == 0 || itr_val < mit_delay))
            mit_delay = itr_val;

        if (s->mit_ide && (pending_ints & (E1000E_ICR_TXQE | E1000E_ICR_TXDW))) {
            uint32_t d = s->mac_reg[TADV] * 4;
            if (d > 0 && (mit_delay == 0 || d < mit_delay))
                mit_delay = d;
        }
        if (s->mac_reg[RDTR] && (pending_ints & E1000E_ICR_RXT0)) {
            uint32_t d = s->mac_reg[RADV] * 4;
            if (d > 0 && (mit_delay == 0 || d < mit_delay))
                mit_delay = d;
        }

        if (mit_delay > 0) {
            if (mit_delay < 500)
                mit_delay = 500;
            s->mit_timer_on = true;
            timer_on_auto(&s->mit_timer, (double) mit_delay * 256.0 / 1000.0);
            s->mit_ide = 0;
            return;
        }
    }

    s->mit_irq_level = (pending_ints != 0);
    if (s->mit_irq_level)
        pci_set_irq(s->pci_slot, PCI_INTA, &s->irq_state);
    else
        pci_clear_irq(s->pci_slot, PCI_INTA, &s->irq_state);
}

static void
e1000e_mit_timer_cb(void *priv)
{
    E1000EState *s = (E1000EState *) priv;
    s->mit_timer_on = false;
    e1000e_set_interrupt_cause(s, s->mac_reg[ICR]);
}

static void
e1000e_set_ics(E1000EState *s, uint32_t val)
{
    e1000e_set_interrupt_cause(s, val | s->mac_reg[ICR]);
}

/*
 * ========================================================================
 *  Link / Autonegotiation
 * ========================================================================
 */
static void
e1000e_link_up(E1000EState *s)
{
    s->mac_reg[STATUS] |= E1000E_STATUS_LU;
    s->phy_reg[0][MII_BMSR] |= MII_BMSR_LINK_ST | MII_BMSR_AN_COMP;
}

static void
e1000e_autoneg_timer_cb(void *priv)
{
    E1000EState *s = (E1000EState *) priv;
    if (s->nic) {
        e1000e_link_up(s);
        e1000e_set_ics(s, E1000E_ICR_LSC);
    }
}

static int
e1000e_set_link_status(void *priv, uint32_t link_state)
{
    E1000EState *s = (E1000EState *) priv;
    uint32_t old_status = s->mac_reg[STATUS];

    if (link_state & NET_LINK_DOWN) {
        s->mac_reg[STATUS] &= ~E1000E_STATUS_LU;
        s->phy_reg[0][MII_BMSR] &= ~(MII_BMSR_LINK_ST | MII_BMSR_AN_COMP);
    } else {
        if (s->phy_reg[0][MII_BMCR] & MII_BMCR_AUTOEN) {
            s->phy_reg[0][MII_BMSR] &= ~MII_BMSR_AN_COMP;
            timer_on_auto(&s->autoneg_timer, 500000.0);
        } else {
            e1000e_link_up(s);
        }
    }

    if (s->mac_reg[STATUS] != old_status)
        e1000e_set_ics(s, E1000E_ICR_LSC);

    return 0;
}

/*
 * ========================================================================
 *  PHY / MDIC (paged PHY)
 * ========================================================================
 */
static uint16_t
e1000e_phy_read(E1000EState *s, uint8_t addr)
{
    if (addr >= E1000E_PHY_PAGE_SIZE)
        return 0;

    if (phy_anypage[addr])
        return s->phy_reg[0][addr];

    if (s->phy_page < E1000E_PHY_PAGES)
        return s->phy_reg[s->phy_page][addr];

    return 0;
}

static void
e1000e_phy_write(E1000EState *s, uint8_t addr, uint16_t val)
{
    if (addr >= E1000E_PHY_PAGE_SIZE)
        return;

    if (addr == PHY_PAGE) {
        s->phy_page = val & 0x07;
        s->phy_reg[0][PHY_PAGE] = val & 0x07;
        return;
    }

    if (addr == MII_BMCR) {
        /* Self-clearing bits: RESET, ANRESTART */
        uint16_t new_val = val & ~(MII_BMCR_RESET | MII_BMCR_ANRESTART);
        s->phy_reg[0][MII_BMCR] = new_val;

        if ((val & MII_BMCR_AUTOEN) && (val & MII_BMCR_ANRESTART)) {
            s->phy_reg[0][MII_BMSR] &= ~MII_BMSR_AN_COMP;
            s->mac_reg[STATUS] &= ~E1000E_STATUS_LU;
            timer_on_auto(&s->autoneg_timer, 500000.0);
        }
        return;
    }

    if (addr == PHY_OEM_BITS) {
        uint16_t old = e1000e_phy_read(s, PHY_OEM_BITS);
        uint16_t new_val = val;
        /* Bit 10: restart AN */
        if ((new_val & (1 << 10)) && !(old & (1 << 10))) {
            s->phy_reg[0][MII_BMSR] &= ~MII_BMSR_AN_COMP;
            timer_on_auto(&s->autoneg_timer, 500000.0);
        }
        if (phy_anypage[addr])
            s->phy_reg[0][addr] = new_val;
        else if (s->phy_page < E1000E_PHY_PAGES)
            s->phy_reg[s->phy_page][addr] = new_val;
        return;
    }

    /* General write */
    if (phy_anypage[addr])
        s->phy_reg[0][addr] = val;
    else if (s->phy_page < E1000E_PHY_PAGES)
        s->phy_reg[s->phy_page][addr] = val;
}

static void
e1000e_set_mdic(E1000EState *s, uint32_t val)
{
    uint32_t data = val & E1000E_MDIC_DATA_MASK;
    uint32_t addr = (val & E1000E_MDIC_REG_MASK) >> E1000E_MDIC_REG_SHIFT;

    if (((val & E1000E_MDIC_PHY_MASK) >> E1000E_MDIC_PHY_SHIFT) != 1) {
        val = s->mac_reg[MDIC] | E1000E_MDIC_ERROR;
    } else if (val & E1000E_MDIC_OP_READ) {
        val = (val ^ data) | e1000e_phy_read(s, (uint8_t) addr);
    } else if (val & E1000E_MDIC_OP_WRITE) {
        e1000e_phy_write(s, (uint8_t) addr, (uint16_t) data);
    }

    s->mac_reg[MDIC] = val | E1000E_MDIC_READY;
    if (val & E1000E_MDIC_INT_EN)
        e1000e_set_ics(s, E1000E_ICR_MDAC);
}

/*
 * ========================================================================
 *  EEPROM (register-based via EERD/EEWR)
 * ========================================================================
 */
static void
e1000e_set_eerd(E1000EState *s, uint32_t val)
{
    if (!(val & E1000E_EERW_START)) {
        s->mac_reg[EERD] = val;
        return;
    }

    uint32_t addr = (val >> E1000E_EERW_ADDR_SHIFT) & E1000E_EERW_ADDR_MASK;
    if (addr < E1000E_EEPROM_SIZE) {
        uint16_t data = s->eeprom_data[addr];
        s->mac_reg[EERD] = E1000E_EERW_DONE |
                           (addr << E1000E_EERW_ADDR_SHIFT) |
                           ((uint32_t) data << E1000E_EERW_DATA_SHIFT);
    } else {
        s->mac_reg[EERD] = E1000E_EERW_DONE | (addr << E1000E_EERW_ADDR_SHIFT);
    }
}

static void
e1000e_set_eewr(E1000EState *s, uint32_t val)
{
    if (!(val & E1000E_EERW_START)) {
        s->mac_reg[EEWR] = val;
        return;
    }

    uint32_t addr = (val >> E1000E_EERW_ADDR_SHIFT) & E1000E_EERW_ADDR_MASK;
    uint16_t data = (val >> E1000E_EERW_DATA_SHIFT) & E1000E_EERW_DATA_MASK;

    if (addr < E1000E_EEPROM_SIZE)
        s->eeprom_data[addr] = data;

    s->mac_reg[EERD] = E1000E_EERW_DONE |
                       (addr << E1000E_EERW_ADDR_SHIFT) |
                       ((uint32_t) data << E1000E_EERW_DATA_SHIFT);
}

static void
e1000e_eeprom_init(E1000EState *s)
{
    memcpy(s->eeprom_data, e1000e_eeprom_template, sizeof(s->eeprom_data));

    /* Patch device ID (word 11=SVID, word 13=SSID) */
    s->eeprom_data[11] = E1000E_VENDOR_ID;
    s->eeprom_data[13] = E1000E_DEV_ID_82574L;

    /* MAC address in words 0-2 */
    s->eeprom_data[0] = s->mac_addr[0] | ((uint16_t) s->mac_addr[1] << 8);
    s->eeprom_data[1] = s->mac_addr[2] | ((uint16_t) s->mac_addr[3] << 8);
    s->eeprom_data[2] = s->mac_addr[4] | ((uint16_t) s->mac_addr[5] << 8);

    /* Recalculate checksum */
    uint32_t csum = 0;
    for (int i = 0; i < E1000E_EEPROM_SIZE - 1; i++)
        csum += s->eeprom_data[i];
    s->eeprom_data[E1000E_EEPROM_SIZE - 1] = (uint16_t)(EEPROM_SUM - csum);
}

/*
 * ========================================================================
 *  RX buffer size
 * ========================================================================
 */
static uint32_t
e1000e_rxbufsize(uint32_t rctl)
{
    rctl &= E1000E_RCTL_BSEX | 0x00030000;
    switch (rctl) {
        case E1000E_RCTL_BSEX | 0x00010000: return 16384;
        case E1000E_RCTL_BSEX | 0x00020000: return 8192;
        case E1000E_RCTL_BSEX | 0x00030000: return 4096;
        case E1000E_RCTL_SZ_1024:  return 1024;
        case E1000E_RCTL_SZ_512:   return 512;
        case E1000E_RCTL_SZ_256:   return 256;
        default: return 2048;
    }
}

/*
 * ========================================================================
 *  RX filtering
 * ========================================================================
 */
static uint32_t
e1000e_crc32_le(const uint8_t *p, int len)
{
    uint32_t crc = 0xFFFFFFFF;
    for (int i = 0; i < len; i++) {
        uint8_t b = p[i];
        for (int j = 0; j < 8; j++) {
            int carry = (crc & 1) ^ (b & 1);
            crc >>= 1;
            b >>= 1;
            if (carry) crc ^= 0xEDB88320;
        }
    }
    return crc;
}

static bool
e1000e_rx_group_filter(E1000EState *s, const uint8_t *buf)
{
    static const uint8_t bcast[ETH_ALEN] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };

    if (s->mac_reg[RCTL] & E1000E_RCTL_UPE)
        return true;

    if (!memcmp(buf, bcast, ETH_ALEN))
        return !!(s->mac_reg[RCTL] & E1000E_RCTL_BAM);

    if (buf[0] & 0x01) {
        if (s->mac_reg[RCTL] & E1000E_RCTL_MPE)
            return true;
        uint32_t shift = (s->mac_reg[RCTL] >> E1000E_RCTL_MO_SHIFT) & 3;
        uint32_t f = e1000e_crc32_le(buf, ETH_ALEN);
        f = ((f >> (26 - (shift << 1))) & 0x00000FFF);
        return !!(s->mac_reg[MTA + (f >> 5)] & (1 << (f & 0x1F)));
    }

    for (int i = 0; i < 16; i++) {
        uint32_t ral = s->mac_reg[RA + i * 2];
        uint32_t rah = s->mac_reg[RA + i * 2 + 1];
        if (!(rah & E1000E_RAH_AV))
            continue;
        uint8_t ra_mac[ETH_ALEN];
        ra_mac[0] = ral & 0xFF;
        ra_mac[1] = (ral >> 8) & 0xFF;
        ra_mac[2] = (ral >> 16) & 0xFF;
        ra_mac[3] = (ral >> 24) & 0xFF;
        ra_mac[4] = rah & 0xFF;
        ra_mac[5] = (rah >> 8) & 0xFF;
        if (!memcmp(buf, ra_mac, ETH_ALEN))
            return true;
    }
    return false;
}

static bool
e1000e_is_vlan_packet(const uint8_t *buf, uint16_t vet)
{
    return (buf[12] == (uint8_t)(vet >> 8)) && (buf[13] == (uint8_t) vet);
}

static bool
e1000e_rx_vlan_filter(E1000EState *s, const uint8_t *buf)
{
    if (!(s->mac_reg[RCTL] & E1000E_RCTL_VFE))
        return true;
    if (!e1000e_is_vlan_packet(buf, (uint16_t) s->mac_reg[VET]))
        return true;
    uint16_t vid = (buf[14] << 8 | buf[15]) & 0x0FFF;
    return !!(s->mac_reg[VFTA + (vid >> 5)] & (1 << (vid & 0x1F)));
}

/*
 * ========================================================================
 *  Statistics helpers
 * ========================================================================
 */
static inline void
e1000e_inc_reg(E1000EState *s, int reg)
{
    if (s->mac_reg[reg] != 0xFFFFFFFF)
        s->mac_reg[reg]++;
}

static inline void
e1000e_grow_8reg(E1000EState *s, int lo_reg, uint32_t addend)
{
    uint64_t val = (uint64_t) s->mac_reg[lo_reg] + (uint64_t) s->mac_reg[lo_reg + 1] * 0x100000000ULL;
    val += addend;
    s->mac_reg[lo_reg] = (uint32_t) val;
    s->mac_reg[lo_reg + 1] = (uint32_t)(val >> 32);
}

static void
e1000e_update_rx_stats(E1000EState *s, int size, int total_size)
{
    static const int regs[] = { PRC64, PRC127, PRC255, PRC511, PRC1023, PRC1522 };
    static const int sizes[] = { 64, 127, 255, 511, 1023, 1522 };

    e1000e_inc_reg(s, TPR);
    e1000e_inc_reg(s, GPRC);
    e1000e_grow_8reg(s, TORL, total_size);
    e1000e_grow_8reg(s, GORCL, total_size);

    for (int i = 0; i < 6; i++) {
        if (size <= sizes[i]) {
            e1000e_inc_reg(s, regs[i]);
            break;
        }
    }
}

static void
e1000e_update_tx_stats(E1000EState *s, int size)
{
    static const int regs[] = { PTC64, PTC127, PTC255, PTC511, PTC1023, PTC1522 };
    static const int sizes[] = { 64, 127, 255, 511, 1023, 1522 };

    e1000e_inc_reg(s, TPT);
    e1000e_inc_reg(s, GPTC);
    e1000e_grow_8reg(s, TOTL, size + ETH_FCS_LEN);
    e1000e_grow_8reg(s, GOTCL, size + ETH_FCS_LEN);

    for (int i = 0; i < 6; i++) {
        if (size + ETH_FCS_LEN <= sizes[i]) {
            e1000e_inc_reg(s, regs[i]);
            break;
        }
    }
}

/*
 * ========================================================================
 *  TX checksum helpers
 * ========================================================================
 */
static void
e1000e_putsum(uint8_t *data, uint32_t n, uint32_t sloc, uint32_t css, uint32_t cse)
{
    uint32_t sum;
    if (cse && cse < n) n = cse + 1;
    if (sloc < n - 1) {
        sum = 0;
        for (uint32_t i = css; i < n; i += 2) {
            uint16_t word;
            if (i + 1 < n)
                word = ((uint16_t) data[i] << 8) | data[i + 1];
            else
                word = (uint16_t) data[i] << 8;
            sum += word;
        }
        while (sum >> 16) sum = (sum & 0xFFFF) + (sum >> 16);
        sum = ~sum & 0xFFFF;
        if (sum == 0) sum = 0xFFFF;
        data[sloc] = (uint8_t)(sum >> 8);
        data[sloc + 1] = (uint8_t)(sum & 0xFF);
    }
}

static void
e1000e_read_tx_ctx_descr(const struct e1000e_context_desc *xp, e1000e_txd_props *props)
{
    uint32_t cmd = le32toh(xp->cmd_and_length);
    props->ipcss = xp->lower_setup.ip_fields.ipcss;
    props->ipcso = xp->lower_setup.ip_fields.ipcso;
    props->ipcse = le16toh(xp->lower_setup.ip_fields.ipcse);
    props->tucss = xp->upper_setup.tcp_fields.tucss;
    props->tucso = xp->upper_setup.tcp_fields.tucso;
    props->tucse = le16toh(xp->upper_setup.tcp_fields.tucse);
    props->paylen = cmd & 0xFFFFF;
    props->hdr_len = (le32toh(xp->tcp_seg_setup.data) >> 8) & 0xFF;
    props->mss = (le32toh(xp->tcp_seg_setup.data) >> 16) & 0xFFFF;
    props->ip  = (cmd & (1 << 25)) ? 1 : 0;
    props->tcp = (cmd & (1 << 24)) ? 1 : 0;
}

/*
 * ========================================================================
 *  TX path (dual queue)
 * ========================================================================
 */
static void
e1000e_send_packet(E1000EState *s, const uint8_t *buf, int size)
{
    if (s->phy_reg[0][MII_BMCR] & MII_BMCR_LOOPBACK) {
        e1000e_do_receive(s, (uint8_t *) buf, size);
    } else {
        network_tx(s->nic, (uint8_t *) buf, size);
    }
    e1000e_update_tx_stats(s, size);
}

static void
e1000e_xmit_seg(E1000EState *s, int q)
{
    e1000e_tx_state *tx = &s->tx[q];
    e1000e_txd_props *props = tx->cptse ? &tx->tso_props : &tx->props;

    if (tx->cptse) {
        unsigned int css = props->ipcss;
        unsigned int frames = tx->tso_frames;

        if (props->ip) {
            tx->data[css + 2] = (uint8_t)((tx->size - css) >> 8);
            tx->data[css + 3] = (uint8_t)(tx->size - css);
            uint16_t ipid = ((uint16_t) tx->data[css + 4] << 8) | tx->data[css + 5];
            ipid += frames;
            tx->data[css + 4] = (uint8_t)(ipid >> 8);
            tx->data[css + 5] = (uint8_t)(ipid);
        } else {
            tx->data[css + 4] = (uint8_t)((tx->size - css) >> 8);
            tx->data[css + 5] = (uint8_t)(tx->size - css);
        }

        css = props->tucss;
        if (props->tcp) {
            uint32_t sofar = frames * props->mss;
            uint32_t seq = ((uint32_t) tx->data[css + 4] << 24) |
                           ((uint32_t) tx->data[css + 5] << 16) |
                           ((uint32_t) tx->data[css + 6] << 8) |
                           tx->data[css + 7];
            seq += sofar;
            tx->data[css + 4] = (uint8_t)(seq >> 24);
            tx->data[css + 5] = (uint8_t)(seq >> 16);
            tx->data[css + 6] = (uint8_t)(seq >> 8);
            tx->data[css + 7] = (uint8_t)(seq);
            if (props->paylen - sofar > props->mss)
                tx->data[css + 13] &= ~9;
        }
        tx->tso_frames++;
    }

    if (tx->sum_needed & E1000E_TXD_POPTS_TXSM)
        e1000e_putsum(tx->data, tx->size, props->tucso, props->tucss, props->tucse);
    if (tx->sum_needed & E1000E_TXD_POPTS_IXSM)
        e1000e_putsum(tx->data, tx->size, props->ipcso, props->ipcss, props->ipcse);

    if (tx->vlan_needed) {
        memmove(tx->vlan, tx->data, 4);
        memmove(tx->data, tx->data + 4, 8);
        memcpy(tx->data + 8, tx->vlan_header, 4);
        e1000e_send_packet(s, tx->vlan, tx->size + 4);
    } else {
        e1000e_send_packet(s, tx->data, tx->size);
    }
}

static void
e1000e_process_tx_desc(E1000EState *s, int q, struct e1000e_tx_desc *dp)
{
    e1000e_tx_state *tx = &s->tx[q];
    uint32_t txd_lower = le32toh(dp->lower.data);
    uint32_t dtype = txd_lower & (E1000E_TXD_CMD_DEXT | E1000E_TXD_DTYP_D);
    unsigned int split_size = txd_lower & 0xFFFF;
    unsigned int bytes, sz;
    unsigned int msh = 0xFFFFF;
    uint64_t addr;
    struct e1000e_context_desc *xp = (struct e1000e_context_desc *) dp;

    s->mit_ide |= (txd_lower & E1000E_TXD_CMD_IDE);

    if (dtype == E1000E_TXD_CMD_DEXT) {
        if (le32toh(xp->cmd_and_length) & E1000E_TXD_CMD_TSE) {
            e1000e_read_tx_ctx_descr(xp, &tx->tso_props);
            tx->tso_frames = 0;
        } else {
            e1000e_read_tx_ctx_descr(xp, &tx->props);
        }
        return;
    } else if (dtype == (E1000E_TXD_CMD_DEXT | E1000E_TXD_DTYP_D)) {
        if (tx->size == 0)
            tx->sum_needed = le32toh(dp->upper.data) >> 8;
        tx->cptse = !!(txd_lower & E1000E_TXD_CMD_TSE);
    } else {
        tx->cptse = false;
    }

    if ((s->mac_reg[CTRL] & E1000E_CTRL_VME) &&
        (txd_lower & E1000E_TXD_CMD_VLE) &&
        (tx->cptse || (txd_lower & E1000E_TXD_CMD_EOP))) {
        tx->vlan_needed = 1;
        tx->vlan_header[0] = (uint8_t)(s->mac_reg[VET] >> 8);
        tx->vlan_header[1] = (uint8_t)(s->mac_reg[VET]);
        tx->vlan_header[2] = (uint8_t)(le16toh(dp->upper.fields.special) >> 8);
        tx->vlan_header[3] = (uint8_t)(le16toh(dp->upper.fields.special));
    }

    addr = le64toh(dp->buffer_addr);
    if (tx->cptse) {
        msh = tx->tso_props.hdr_len + tx->tso_props.mss;
        do {
            bytes = split_size;
            if (tx->size >= msh) goto eop;
            if (tx->size + bytes > msh) bytes = msh - tx->size;
            bytes = (bytes < (unsigned)(sizeof(tx->data) - tx->size)) ? bytes : (unsigned)(sizeof(tx->data) - tx->size);
            dma_bm_read(addr, tx->data + tx->size, bytes, 1);
            sz = tx->size + bytes;
            if (sz >= tx->tso_props.hdr_len && tx->size < tx->tso_props.hdr_len)
                memcpy(tx->header, tx->data, tx->tso_props.hdr_len);
            tx->size = (uint16_t) sz;
            addr += bytes;
            if (sz == msh) {
                e1000e_xmit_seg(s, q);
                memcpy(tx->data, tx->header, tx->tso_props.hdr_len);
                tx->size = tx->tso_props.hdr_len;
            }
            split_size -= bytes;
        } while (bytes && split_size);
    } else {
        split_size = (split_size < (unsigned)(sizeof(tx->data) - tx->size)) ? split_size : (unsigned)(sizeof(tx->data) - tx->size);
        dma_bm_read(addr, tx->data + tx->size, split_size, 1);
        tx->size += (uint16_t) split_size;
    }

eop:
    if (!(txd_lower & E1000E_TXD_CMD_EOP))
        return;
    if (!(tx->cptse && tx->size < tx->tso_props.hdr_len))
        e1000e_xmit_seg(s, q);

    tx->tso_frames = 0;
    tx->sum_needed = 0;
    tx->vlan_needed = 0;
    tx->size = 0;
    tx->cptse = false;
}

static uint32_t
e1000e_txdesc_writeback(E1000EState *s, uint32_t base, struct e1000e_tx_desc *dp)
{
    uint32_t txd_lower = le32toh(dp->lower.data);
    if (!(txd_lower & (E1000E_TXD_CMD_RS | E1000E_TXD_CMD_RPS)))
        return 0;
    uint32_t txd_upper = (le32toh(dp->upper.data) | E1000E_TXD_STAT_DD) &
                         ~(E1000E_TXD_STAT_EC | E1000E_TXD_STAT_LC | E1000E_TXD_STAT_TU);
    dp->upper.data = htole32(txd_upper);
    dma_bm_write(base + offsetof(struct e1000e_tx_desc, upper),
                 (uint8_t *) &dp->upper, sizeof(dp->upper), 1);
    return E1000E_ICR_TXDW;
}

/* Get TX descriptor ring base/head/tail/len for a given queue */
static void
e1000e_get_tx_ring(E1000EState *s, int q, uint32_t *tdbal, uint32_t *tdbah,
                   uint32_t *tdlen, uint32_t *tdh, uint32_t *tdt)
{
    if (q == 0) {
        *tdbal = s->mac_reg[TDBAL0]; *tdbah = s->mac_reg[TDBAH0];
        *tdlen = s->mac_reg[TDLEN0]; *tdh = s->mac_reg[TDH0]; *tdt = s->mac_reg[TDT0];
    } else {
        *tdbal = s->mac_reg[TDBAL1]; *tdbah = s->mac_reg[TDBAH1];
        *tdlen = s->mac_reg[TDLEN1]; *tdh = s->mac_reg[TDH1]; *tdt = s->mac_reg[TDT1];
    }
}

static void
e1000e_set_tdh(E1000EState *s, int q, uint32_t val)
{
    if (q == 0) s->mac_reg[TDH0] = val;
    else        s->mac_reg[TDH1] = val;
}

static uint32_t
e1000e_get_tdh(E1000EState *s, int q)
{
    return (q == 0) ? s->mac_reg[TDH0] : s->mac_reg[TDH1];
}

static void
e1000e_start_xmit(E1000EState *s, int q)
{
    uint32_t tdbal_val, tdbah_val, tdlen_val, tdh_val, tdt_val;
    struct e1000e_tx_desc desc;
    uint32_t base;
    uint32_t tdh_start;
    uint32_t cause = E1000E_ICR_TXQE;
    e1000e_tx_state *tx = &s->tx[q];
    uint32_t tarc = (q == 0) ? s->mac_reg[TARC0] : s->mac_reg[TARC1];

    if (!(s->mac_reg[TCTL] & E1000E_TCTL_EN))
        return;
    if (!(tarc & E1000E_TARC_ENABLE))
        return;
    if (tx->busy)
        return;

    tx->busy = true;
    e1000e_get_tx_ring(s, q, &tdbal_val, &tdbah_val, &tdlen_val, &tdh_val, &tdt_val);
    tdh_start = tdh_val;

    while (tdh_val != tdt_val) {
        uint64_t ring_base = ((uint64_t) tdbah_val << 32) | (tdbal_val & ~0xFU);
        base = (uint32_t)(ring_base + sizeof(struct e1000e_tx_desc) * tdh_val);

        dma_bm_read(base, (uint8_t *) &desc, sizeof(desc), 1);
        e1000e_process_tx_desc(s, q, &desc);
        cause |= e1000e_txdesc_writeback(s, base, &desc);

        if (++tdh_val * sizeof(desc) >= tdlen_val)
            tdh_val = 0;
        e1000e_set_tdh(s, q, tdh_val);

        if (tdh_val == tdh_start || tdh_start >= tdlen_val / sizeof(desc))
            break;
    }

    tx->busy = false;
    e1000e_set_ics(s, cause | (q == 0 ? E1000E_ICR_TXQ0 : E1000E_ICR_TXQ1));
}

/*
 * ========================================================================
 *  RX path (uses queue 0 for all packets; simplified RSS)
 * ========================================================================
 */
static bool
e1000e_has_rxbufs(E1000EState *s, uint32_t total_size)
{
    int bufs;
    if (total_size <= s->rxbuf_size)
        return s->mac_reg[RDH0] != s->mac_reg[RDT0];

    if (s->mac_reg[RDH0] < s->mac_reg[RDT0])
        bufs = s->mac_reg[RDT0] - s->mac_reg[RDH0];
    else if (s->mac_reg[RDH0] > s->mac_reg[RDT0])
        bufs = s->mac_reg[RDLEN0] / sizeof(struct e1000e_rx_desc) +
               s->mac_reg[RDT0] - s->mac_reg[RDH0];
    else
        return false;

    return total_size <= (uint32_t) bufs * s->rxbuf_size;
}

static int
e1000e_do_receive(void *priv, uint8_t *buf, int size_)
{
    E1000EState *s = (E1000EState *) priv;
    struct e1000e_rx_desc desc;
    uint32_t base;
    uint32_t rdh_start;
    uint32_t n;
    uint32_t rdt;
    size_t   size = (size_t) size_;
    size_t   desc_offset;
    size_t   desc_size;
    size_t   total_size;
    uint16_t vlan_special = 0;
    uint8_t  vlan_status = 0;

    if (!(s->mac_reg[RCTL] & E1000E_RCTL_EN))
        return 0;
    if (!(s->mac_reg[STATUS] & E1000E_STATUS_LU))
        return 0;

    if (size > (s->mac_reg[RCTL] & E1000E_RCTL_LPE ? 16384 : ETH_MAX_PKT))
        return (int) size;

    if (!e1000e_rx_group_filter(s, buf))
        return (int) size;
    if (!e1000e_rx_vlan_filter(s, buf))
        return (int) size;

    /* VLAN stripping */
    if ((s->mac_reg[CTRL] & E1000E_CTRL_VME) &&
        s->mac_reg[VET] &&
        e1000e_is_vlan_packet(buf, (uint16_t) s->mac_reg[VET])) {
        vlan_special = htole16((uint16_t)((buf[14] << 8) | buf[15]));
        vlan_status = E1000E_RXD_STAT_VP;
        memmove(buf + 4, buf, 12);
        buf += 4;
        size -= 4;
    }

    total_size = size;
    if (!(s->mac_reg[RCTL] & E1000E_RCTL_SECRC))
        total_size += ETH_FCS_LEN;

    rdh_start = s->mac_reg[RDH0];
    desc_offset = 0;

    if (!e1000e_has_rxbufs(s, (uint32_t) total_size)) {
        e1000e_inc_reg(s, RNBC);
        e1000e_inc_reg(s, MPC);
        e1000e_set_ics(s, E1000E_ICR_RXO);
        return -1;
    }

    do {
        desc_size = total_size - desc_offset;
        if (desc_size > s->rxbuf_size)
            desc_size = s->rxbuf_size;

        uint64_t ring_base = ((uint64_t) s->mac_reg[RDBAH0] << 32) | (s->mac_reg[RDBAL0] & ~0xFU);
        base = (uint32_t)(ring_base + sizeof(struct e1000e_rx_desc) * s->mac_reg[RDH0]);

        dma_bm_read(base, (uint8_t *) &desc, sizeof(desc), 1);
        desc.special = vlan_special;
        desc.status &= ~E1000E_RXD_STAT_DD;

        if (desc.buffer_addr) {
            if (desc_offset < size) {
                size_t copy_size = size - desc_offset;
                if (copy_size > s->rxbuf_size)
                    copy_size = s->rxbuf_size;
                dma_bm_write((uint32_t) le64toh(desc.buffer_addr),
                             buf + desc_offset, (uint32_t) copy_size, 1);
            }
            desc_offset += desc_size;
            desc.length = htole16((uint16_t) desc_size);
            if (desc_offset >= total_size)
                desc.status |= E1000E_RXD_STAT_EOP | E1000E_RXD_STAT_IXSM;
            else
                desc.status &= ~E1000E_RXD_STAT_EOP;
        }

        dma_bm_write(base, (uint8_t *) &desc, sizeof(desc), 1);
        desc.status |= (vlan_status | E1000E_RXD_STAT_DD);
        dma_bm_write(base + offsetof(struct e1000e_rx_desc, status),
                     &desc.status, sizeof(desc.status), 1);

        if (++s->mac_reg[RDH0] * sizeof(desc) >= s->mac_reg[RDLEN0])
            s->mac_reg[RDH0] = 0;

        if (s->mac_reg[RDH0] == rdh_start ||
            rdh_start >= s->mac_reg[RDLEN0] / sizeof(desc)) {
            e1000e_inc_reg(s, RNBC);
            e1000e_set_ics(s, E1000E_ICR_RXO);
            return -1;
        }
    } while (desc_offset < total_size);

    e1000e_update_rx_stats(s, (int) size, (int) total_size);

    n = E1000E_ICR_RXT0 | E1000E_ICR_RXQ0;
    rdt = s->mac_reg[RDT0];
    if (rdt < s->mac_reg[RDH0])
        rdt += s->mac_reg[RDLEN0] / sizeof(struct e1000e_rx_desc);
    if (((rdt - s->mac_reg[RDH0]) * sizeof(struct e1000e_rx_desc)) <=
        (s->mac_reg[RDLEN0] >> s->rxbuf_min_shift))
        n |= E1000E_ICR_RXDMT0;

    e1000e_set_ics(s, n);
    return (int) size;
}

/*
 * ========================================================================
 *  Register read/write dispatch
 * ========================================================================
 */
static uint32_t
mac_readreg(E1000EState *s, int index)
{
    return s->mac_reg[index];
}

static uint32_t
mac_icr_read(E1000EState *s, int index)
{
    uint32_t ret = s->mac_reg[ICR];

    /* Clear on read for legacy INTx */
    if (s->mac_reg[CTRL_EXT] & E1000E_CTRL_EXT_IAME) {
        /* Auto-mask: clear IMS by IAM */
        s->mac_reg[IMS] &= ~s->mac_reg[IAM];
    }
    e1000e_set_interrupt_cause(s, 0);
    return ret;
}

static uint32_t
mac_read_clr4(E1000EState *s, int index)
{
    uint32_t ret = s->mac_reg[index];
    s->mac_reg[index] = 0;
    return ret;
}

static uint32_t
mac_read_clr8(E1000EState *s, int index)
{
    uint32_t ret = s->mac_reg[index];
    s->mac_reg[index] = 0;
    s->mac_reg[index - 1] = 0;
    return ret;
}

static uint32_t
mac_read_swsm(E1000EState *s, int index)
{
    uint32_t ret = s->mac_reg[SWSM];
    s->mac_reg[SWSM] |= 1; /* Set SMBI semaphore */
    return ret;
}

static uint32_t
e1000e_mmio_read_reg(E1000EState *s, uint32_t addr)
{
    unsigned int index = (addr & 0x1FFFF) >> 2;
    if (index >= E1000E_MAC_REG_COUNT)
        return 0;

    switch (index) {
        case ICR:    return mac_icr_read(s, index);
        case EERD:   return s->mac_reg[EERD];
        case EECD:   return s->mac_reg[EECD];
        case SWSM:   return mac_read_swsm(s, index);

        case TORH:  case TOTH:  case GORCH: case GOTCH:
            return mac_read_clr8(s, index);

        case PRC64: case PRC127: case PRC255: case PRC511:
        case PRC1023: case PRC1522:
        case PTC64: case PTC127: case PTC255: case PTC511:
        case PTC1023: case PTC1522:
        case GPRC: case GPTC: case TPT: case TPR:
        case RUC: case ROC: case BPRC: case MPRC:
        case TSCTC: case BPTC: case MPTC:
        case CRCERRS: case ALGNERRC: case SYMERRS: case RXERRC:
        case MPC: case SCC: case ECOL: case MCC:
        case LATECOL: case COLC: case DC: case TNCRS:
        case SEQEC: case CEXTERR: case RLEC:
        case XONRXC: case XONTXC: case XOFFRXC: case XOFFTXC:
        case FCRUC: case RNBC: case RFC: case RJC:
        case TSCTFC:
            return mac_read_clr4(s, index);

        default:
            return s->mac_reg[index];
    }
}

static void
set_16bit(E1000EState *s, int index, uint32_t val) { s->mac_reg[index] = val & 0xFFFF; }
static void
set_11bit(E1000EState *s, int index, uint32_t val) { s->mac_reg[index] = val & 0x7FF; }
static void
set_13bit(E1000EState *s, int index, uint32_t val) { s->mac_reg[index] = val & 0x1FFF; }
static void
set_4bit(E1000EState *s, int index, uint32_t val) { s->mac_reg[index] = val & 0xF; }

static void
e1000e_mmio_write_reg(E1000EState *s, uint32_t addr, uint32_t val)
{
    unsigned int index = (addr & 0x1FFFF) >> 2;
    if (index >= E1000E_MAC_REG_COUNT)
        return;

    switch (index) {
        /* EEPROM */
        case EERD:    e1000e_set_eerd(s, val); break;
        case EEWR:    e1000e_set_eewr(s, val); break;
        case EECD:    s->mac_reg[EECD] = (val & ~(E1000E_EECD_PRES | E1000E_EECD_AUTO_RD)) |
                                          (s->mac_reg[EECD] & (E1000E_EECD_PRES | E1000E_EECD_AUTO_RD)); break;

        /* PHY */
        case MDIC:    e1000e_set_mdic(s, val); break;

        /* Interrupts */
        case ICR:     e1000e_set_interrupt_cause(s, s->mac_reg[ICR] & ~val); break;
        case ICS:     e1000e_set_ics(s, val); break;
        case IMS:     s->mac_reg[IMS] |= val; e1000e_set_ics(s, 0); break;
        case IMC:     s->mac_reg[IMS] &= ~val; e1000e_set_ics(s, 0); break;
        case IAM:     s->mac_reg[IAM] = val; break;
        case IVAR:    s->mac_reg[IVAR] = val; break;
        case EIAC:    s->mac_reg[EIAC] = val; break;

        /* Control */
        case CTRL:
            s->mac_reg[CTRL] = val & ~E1000E_CTRL_RST;
            if (val & E1000E_CTRL_PHY_RST)
                s->mac_reg[STATUS] |= E1000E_STATUS_PHYRA;
            break;
        case CTRL_DUP: s->mac_reg[CTRL] = val & ~E1000E_CTRL_RST; break;
        case CTRL_EXT: s->mac_reg[CTRL_EXT] = val; break;

        /* RX control */
        case RCTL:
            s->mac_reg[RCTL] = val;
            s->rxbuf_size = e1000e_rxbufsize(val);
            s->rxbuf_min_shift = ((val / 0x100) & 3) + 1;
            s->use_extended_rx_desc = !!(s->mac_reg[RFCTL] & E1000E_RFCTL_EXTEN);
            break;
        case RFCTL:
            s->mac_reg[RFCTL] = val;
            s->use_extended_rx_desc = !!(val & E1000E_RFCTL_EXTEN);
            break;

        /* TX control - starts both queues */
        case TCTL:
            s->mac_reg[TCTL] = val;
            s->mac_reg[TDT0] &= 0xFFFF;
            e1000e_start_xmit(s, 0);
            e1000e_start_xmit(s, 1);
            break;
        case TDT0:  set_16bit(s, index, val); e1000e_start_xmit(s, 0); break;
        case TDT1:  set_16bit(s, index, val); e1000e_start_xmit(s, 1); break;
        case TDH0:  case TDH1: set_16bit(s, index, val); break;

        /* RX tail - kick receive */
        case RDT0:  s->mac_reg[index] = val & 0xFFFF; break;
        case RDT1:  s->mac_reg[index] = val & 0xFFFF; break;
        case RDH0:  case RDH1: set_16bit(s, index, val); break;

        /* Descriptor lengths */
        case TDLEN0: case TDLEN1: case RDLEN0: case RDLEN1:
            s->mac_reg[index] = val & 0xFFF80; break;

        /* Interrupt timers */
        case ITR:
            s->itr_guest_value = val & 0xFFFF;
            s->mac_reg[ITR] = (val & 0xFFFF) < 500 ? 500 : (val & 0xFFFF);
            break;
        case RDTR: case RADV: case TADV: case TIDV: case RAID:
            set_16bit(s, index, val); break;

        /* TARC / TXDCTL / RXDCTL */
        case TARC0: case TARC1: s->mac_reg[index] = val; break;
        case TXDCTL0: case TXDCTL1: s->mac_reg[index] = val; break;
        case RXDCTL0: case RXDCTL1: s->mac_reg[index] = val; break;

        /* FIFO debug */
        case TDFH: case TDFT: set_11bit(s, index, val); break;
        case TDFHS: case TDFTS: case TDFPC: set_13bit(s, index, val); break;
        case RDFH: case RDFT: set_13bit(s, index, val); break;
        case RDFHS: case RDFTS: case RDFPC: set_13bit(s, index, val); break;
        case AIT:  set_16bit(s, index, val); break;

        /* General writable */
        case PBA: case PBS: case SWSM: case FWSM: case WUFC: case LEDCTL:
        case TDBAL0: case TDBAH0: case TDBAL1: case TDBAH1:
        case RDBAL0: case RDBAH0: case RDBAL1: case RDBAH1:
        case VET: case FCRUC: case IPAV: case WUC: case WUS:
        case FCAL: case FCAH: case FCT: case FCRTL: case FCRTH:
        case TIPG: case GCR: case GCR2: case FACTPS: case PBACLR:
        case PSRCTL: case RXCSUM: case MRQC: case MANC:
        case EXTCNF_CTRL: case EXTCNF_SIZE: case POEMB:
        case EEMNGCTL: case EEMNGDATA:
        case FLA:
            s->mac_reg[index] = val; break;

        default:
            if (index >= RA && index < RA + 32) { s->mac_reg[index] = val; break; }
            if (index >= MTA && index < MTA + E1000E_MC_TBL_SIZE) { s->mac_reg[index] = val; break; }
            if (index >= VFTA && index < VFTA + E1000E_VLAN_FILTER_TBL_SIZE) { s->mac_reg[index] = val; break; }
            if (index >= WUPM && index < WUPM + 32) { s->mac_reg[index] = val; break; }
            if (index >= RETA && index < RETA + 32) { s->mac_reg[index] = val; break; }
            if (index >= RSSRK && index < RSSRK + 32) { s->mac_reg[index] = val; break; }
            if (index >= FFLT && index < FFLT + 7) { set_11bit(s, index, val); break; }
            if ((index >= FFMT && index < FFMT + 255) ||
                (index >= FFVT && index < FFVT + 255)) { s->mac_reg[index] = val; break; }
            if ((index >= IP4AT && index < IP4AT + 7) ||
                (index >= IP6AT && index < IP6AT + 4)) { s->mac_reg[index] = val; break; }
            if (index >= PBM && index < PBM + 16384) { s->mac_reg[index] = val; break; }
            e1000e_log("E1000E: MMIO write unknown reg 0x%05X = 0x%08X\n", index << 2, val);
            break;
    }
}

/*
 * ========================================================================
 *  MMIO callbacks (BAR0)
 * ========================================================================
 */
static uint8_t
e1000e_mmio_readb(uint32_t addr, void *priv)
{
    E1000EState *s = (E1000EState *) priv;
    uint32_t aligned = addr & ~3;
    uint32_t val = e1000e_mmio_read_reg(s, aligned - s->mem_base);
    return (uint8_t)(val >> (8 * (addr & 3)));
}

static uint16_t
e1000e_mmio_readw(uint32_t addr, void *priv)
{
    E1000EState *s = (E1000EState *) priv;
    uint32_t aligned = addr & ~3;
    uint32_t val = e1000e_mmio_read_reg(s, aligned - s->mem_base);
    return (uint16_t)(val >> (8 * (addr & 3)));
}

static uint32_t
e1000e_mmio_readl(uint32_t addr, void *priv)
{
    E1000EState *s = (E1000EState *) priv;
    return e1000e_mmio_read_reg(s, addr - s->mem_base);
}

static void
e1000e_mmio_writeb(uint32_t addr, uint8_t val, void *priv)
{
    E1000EState *s = (E1000EState *) priv;
    uint32_t aligned = addr & ~3;
    uint32_t cur = e1000e_mmio_read_reg(s, aligned - s->mem_base);
    int shift = 8 * (addr & 3);
    cur = (cur & ~(0xFF << shift)) | ((uint32_t) val << shift);
    e1000e_mmio_write_reg(s, aligned - s->mem_base, cur);
}

static void
e1000e_mmio_writew(uint32_t addr, uint16_t val, void *priv)
{
    E1000EState *s = (E1000EState *) priv;
    uint32_t aligned = addr & ~3;
    uint32_t cur = e1000e_mmio_read_reg(s, aligned - s->mem_base);
    int shift = 8 * (addr & 3);
    cur = (cur & ~(0xFFFF << shift)) | ((uint32_t) val << shift);
    e1000e_mmio_write_reg(s, aligned - s->mem_base, cur);
}

static void
e1000e_mmio_writel(uint32_t addr, uint32_t val, void *priv)
{
    E1000EState *s = (E1000EState *) priv;
    e1000e_mmio_write_reg(s, addr - s->mem_base, val);
}

/*
 * Dummy BAR1 (Flash) and BAR3 (MSI-X) handlers
 */
static uint8_t  e1000e_flash_readb(uint32_t addr, void *priv) { (void) addr; (void) priv; return 0xFF; }
static uint16_t e1000e_flash_readw(uint32_t addr, void *priv) { (void) addr; (void) priv; return 0xFFFF; }
static uint32_t e1000e_flash_readl(uint32_t addr, void *priv) { (void) addr; (void) priv; return 0xFFFFFFFF; }
static void e1000e_flash_writeb(uint32_t addr, uint8_t val, void *priv) { (void) addr; (void) val; (void) priv; }
static void e1000e_flash_writew(uint32_t addr, uint16_t val, void *priv) { (void) addr; (void) val; (void) priv; }
static void e1000e_flash_writel(uint32_t addr, uint32_t val, void *priv) { (void) addr; (void) val; (void) priv; }

static uint8_t  e1000e_msix_readb(uint32_t addr, void *priv) { (void) addr; (void) priv; return 0xFF; }
static uint16_t e1000e_msix_readw(uint32_t addr, void *priv) { (void) addr; (void) priv; return 0xFFFF; }
static uint32_t e1000e_msix_readl(uint32_t addr, void *priv) { (void) addr; (void) priv; return 0xFFFFFFFF; }
static void e1000e_msix_writeb(uint32_t addr, uint8_t val, void *priv) { (void) addr; (void) val; (void) priv; }
static void e1000e_msix_writew(uint32_t addr, uint16_t val, void *priv) { (void) addr; (void) val; (void) priv; }
static void e1000e_msix_writel(uint32_t addr, uint32_t val, void *priv) { (void) addr; (void) val; (void) priv; }

/*
 * ========================================================================
 *  I/O port handlers (BAR2 - 32 bytes, indirect)
 * ========================================================================
 */
#define E1000E_IOADDR 0x00
#define E1000E_IODATA 0x04

static uint8_t  e1000e_io_readb(uint16_t port, void *priv) { (void) port; (void) priv; return 0xFF; }
static uint16_t e1000e_io_readw(uint16_t port, void *priv) { (void) port; (void) priv; return 0xFFFF; }

static uint32_t
e1000e_io_readl(uint16_t port, void *priv)
{
    E1000EState *s = (E1000EState *) priv;
    uint16_t off = port - s->io_base;
    if (off == E1000E_IODATA)
        return e1000e_mmio_read_reg(s, s->ioaddr);
    return 0;
}

static void e1000e_io_writeb(uint16_t port, uint8_t val, void *priv) { (void) port; (void) val; (void) priv; }
static void e1000e_io_writew(uint16_t port, uint16_t val, void *priv) { (void) port; (void) val; (void) priv; }

static void
e1000e_io_writel(uint16_t port, uint32_t val, void *priv)
{
    E1000EState *s = (E1000EState *) priv;
    uint16_t off = port - s->io_base;
    if (off == E1000E_IOADDR)
        s->ioaddr = val & 0x1FFFF;
    else if (off == E1000E_IODATA)
        e1000e_mmio_write_reg(s, s->ioaddr, val);
}

/*
 * ========================================================================
 *  PCI config space
 * ========================================================================
 */
static uint8_t
e1000e_pci_read(UNUSED(int func), int addr, UNUSED(int len), void *priv)
{
    E1000EState *s = (E1000EState *) priv;

    switch (addr) {
        case 0x00: return E1000E_VENDOR_ID & 0xFF;
        case 0x01: return (E1000E_VENDOR_ID >> 8) & 0xFF;
        case 0x02: return E1000E_DEV_ID_82574L & 0xFF;
        case 0x03: return (E1000E_DEV_ID_82574L >> 8) & 0xFF;
        case 0x06: return 0x10;  /* Status: capabilities list */
        case 0x07: return 0x02;
        case 0x08: return 0x00;  /* Revision */
        case 0x09: return 0x00;
        case 0x0A: return 0x00;  /* Ethernet subclass */
        case 0x0B: return 0x02;  /* Network class */
        case 0x0D: return s->pci_conf[0x0D];
        case 0x10: return 0x00;  /* BAR0: Memory 128KB */
        case 0x14: return 0x00;  /* BAR1: Memory 128KB (Flash) */
        case 0x18: return 0x01;  /* BAR2: I/O 32 bytes */
        case 0x1C: return 0x00;  /* BAR3: Memory 16KB (MSI-X) */
        case 0x2C: return E1000E_VENDOR_ID & 0xFF;
        case 0x2D: return (E1000E_VENDOR_ID >> 8) & 0xFF;
        case 0x2E: return E1000E_DEV_ID_82574L & 0xFF;
        case 0x2F: return (E1000E_DEV_ID_82574L >> 8) & 0xFF;
        case 0x3D: return PCI_INTA;
        case 0x3E: return 0xFF;
        case 0x3F: return 0x00;
        default:   return s->pci_conf[addr & 0xFF];
    }
}

static void
e1000e_pci_write(UNUSED(int func), int addr, UNUSED(int len), uint8_t val, void *priv)
{
    E1000EState *s = (E1000EState *) priv;

    switch (addr) {
        case 0x04: /* Command */
            io_removehandler(s->io_base, E1000E_IOPORT_SIZE,
                             e1000e_io_readb, e1000e_io_readw, e1000e_io_readl,
                             e1000e_io_writeb, e1000e_io_writew, e1000e_io_writel, priv);
            mem_mapping_disable(&s->bar_mem);
            mem_mapping_disable(&s->bar_flash);
            mem_mapping_disable(&s->bar_msix);

            s->pci_conf[0x04] = val;

            if (val & PCI_COMMAND_IO)
                io_sethandler(s->io_base, E1000E_IOPORT_SIZE,
                              e1000e_io_readb, e1000e_io_readw, e1000e_io_readl,
                              e1000e_io_writeb, e1000e_io_writew, e1000e_io_writel, priv);
            if (val & PCI_COMMAND_MEM) {
                if (s->mem_base)
                    mem_mapping_enable(&s->bar_mem);
                if (s->flash_base)
                    mem_mapping_enable(&s->bar_flash);
                if (s->msix_base)
                    mem_mapping_enable(&s->bar_msix);
            }
            break;

        case 0x05: s->pci_conf[0x05] = val & 0x01; break;
        case 0x0C: s->pci_conf[0x0C] = val; break;
        case 0x0D: s->pci_conf[0x0D] = val; break;

        /* BAR0 (MMIO 128KB) */
        case 0x10: case 0x11: case 0x12: case 0x13:
            s->pci_conf[addr] = val;
            s->mem_base = (s->pci_conf[0x10] & 0xF0) |
                          ((uint32_t) s->pci_conf[0x11] << 8) |
                          ((uint32_t) s->pci_conf[0x12] << 16) |
                          ((uint32_t) s->pci_conf[0x13] << 24);
            s->mem_base &= 0xFFFE0000;
            if ((s->pci_conf[0x04] & PCI_COMMAND_MEM) && s->mem_base)
                mem_mapping_set_addr(&s->bar_mem, s->mem_base, E1000E_MMIO_SIZE);
            break;

        /* BAR1 (Flash 128KB) */
        case 0x14: case 0x15: case 0x16: case 0x17:
            s->pci_conf[addr] = val;
            s->flash_base = (s->pci_conf[0x14] & 0xF0) |
                            ((uint32_t) s->pci_conf[0x15] << 8) |
                            ((uint32_t) s->pci_conf[0x16] << 16) |
                            ((uint32_t) s->pci_conf[0x17] << 24);
            s->flash_base &= 0xFFFE0000;
            if ((s->pci_conf[0x04] & PCI_COMMAND_MEM) && s->flash_base)
                mem_mapping_set_addr(&s->bar_flash, s->flash_base, E1000E_FLASH_SIZE);
            break;

        /* BAR2 (I/O 32 bytes) */
        case 0x18: case 0x19:
            io_removehandler(s->io_base, E1000E_IOPORT_SIZE,
                             e1000e_io_readb, e1000e_io_readw, e1000e_io_readl,
                             e1000e_io_writeb, e1000e_io_writew, e1000e_io_writel, priv);
            s->pci_conf[addr] = val;
            s->io_base = (s->pci_conf[0x18] & 0xE0) |
                         ((uint16_t) s->pci_conf[0x19] << 8);
            if (s->pci_conf[0x04] & PCI_COMMAND_IO)
                io_sethandler(s->io_base, E1000E_IOPORT_SIZE,
                              e1000e_io_readb, e1000e_io_readw, e1000e_io_readl,
                              e1000e_io_writeb, e1000e_io_writew, e1000e_io_writel, priv);
            break;

        /* BAR3 (MSI-X 16KB) */
        case 0x1C: case 0x1D: case 0x1E: case 0x1F:
            s->pci_conf[addr] = val;
            s->msix_base = (s->pci_conf[0x1C] & 0xF0) |
                           ((uint32_t) s->pci_conf[0x1D] << 8) |
                           ((uint32_t) s->pci_conf[0x1E] << 16) |
                           ((uint32_t) s->pci_conf[0x1F] << 24);
            s->msix_base &= 0xFFFFC000;
            if ((s->pci_conf[0x04] & PCI_COMMAND_MEM) && s->msix_base)
                mem_mapping_set_addr(&s->bar_msix, s->msix_base, E1000E_MSIX_SIZE);
            break;

        case 0x3C: s->pci_conf[0x3C] = val; break;
        default: break;
    }
}

/*
 * ========================================================================
 *  Device reset
 * ========================================================================
 */
static void
e1000e_reset(void *priv)
{
    E1000EState *s = (E1000EState *) priv;

    timer_disable(&s->mit_timer);
    timer_disable(&s->autoneg_timer);
    s->mit_timer_on = false;
    s->mit_irq_level = false;
    s->mit_ide = 0;
    s->itr_guest_value = 0;

    /* Reset PHY (all pages) */
    memset(s->phy_reg, 0, sizeof(s->phy_reg));
    memcpy(s->phy_reg[0], phy_reg_init_page0, sizeof(phy_reg_init_page0));
    s->phy_page = 0;

    /* Reset MAC registers */
    memset(s->mac_reg, 0, sizeof(s->mac_reg));
    memcpy(s->mac_reg, mac_reg_init, sizeof(mac_reg_init));
    s->mac_reg[VET] = ETH_P_VLAN;

    /* EERD starts DONE */
    s->mac_reg[EERD] = E1000E_EERW_DONE;

    /* RX buf */
    s->rxbuf_size = 2048;
    s->rxbuf_min_shift = 1;
    s->use_extended_rx_desc = false;

    /* Reset TX state (both queues) */
    for (int q = 0; q < E1000E_NUM_QUEUES; q++)
        memset(&s->tx[q], 0, sizeof(s->tx[q]));

    /* I/O addr */
    s->ioaddr = 0;

    /* RA[0] = MAC */
    s->mac_reg[RA] = s->mac_addr[0] |
                     ((uint32_t) s->mac_addr[1] << 8) |
                     ((uint32_t) s->mac_addr[2] << 16) |
                     ((uint32_t) s->mac_addr[3] << 24);
    s->mac_reg[RA + 1] = s->mac_addr[4] |
                         ((uint32_t) s->mac_addr[5] << 8) |
                         E1000E_RAH_AV;
}

/*
 * ========================================================================
 *  Device init / close
 * ========================================================================
 */
static void
e1000e_pci_timer_cb(void *priv)
{
    E1000EState *s = (E1000EState *) priv;
    timer_on_auto(&s->pci_timer, 1000000.0 / (double) cpu_pci_speed);
}

static void *
e1000e_init(const device_t *info)
{
    E1000EState *s = calloc(1, sizeof(E1000EState));
    uint32_t     mac;
    uint8_t      mac_bytes[6];

    s->inst = device_get_instance();

    /* PCI card setup */
    mem_mapping_add(&s->bar_mem, 0, 0,
                    e1000e_mmio_readb, e1000e_mmio_readw, e1000e_mmio_readl,
                    e1000e_mmio_writeb, e1000e_mmio_writew, e1000e_mmio_writel,
                    NULL, MEM_MAPPING_EXTERNAL, s);
    mem_mapping_add(&s->bar_flash, 0, 0,
                    e1000e_flash_readb, e1000e_flash_readw, e1000e_flash_readl,
                    e1000e_flash_writeb, e1000e_flash_writew, e1000e_flash_writel,
                    NULL, MEM_MAPPING_EXTERNAL, s);
    mem_mapping_add(&s->bar_msix, 0, 0,
                    e1000e_msix_readb, e1000e_msix_readw, e1000e_msix_readl,
                    e1000e_msix_writeb, e1000e_msix_writew, e1000e_msix_writel,
                    NULL, MEM_MAPPING_EXTERNAL, s);

    pci_add_card(PCI_ADD_NORMAL, e1000e_pci_read, e1000e_pci_write, s, &s->pci_slot);
    s->pci_conf[0x0D] = 0x40; /* Latency timer */

    /* MAC address - Intel OUI 00:1B:21 */
    mac_bytes[0] = 0x00;
    mac_bytes[1] = 0x1B;
    mac_bytes[2] = 0x21;

    mac = device_get_config_mac("mac", -1);
    if (mac & 0xFF000000) {
        mac_bytes[3] = random_generate();
        mac_bytes[4] = random_generate();
        mac_bytes[5] = random_generate();
        mac = ((int) mac_bytes[3] << 16) | ((int) mac_bytes[4] << 8) | (int) mac_bytes[5];
        device_set_config_mac("mac", mac);
    } else {
        mac_bytes[3] = (mac >> 16) & 0xFF;
        mac_bytes[4] = (mac >> 8) & 0xFF;
        mac_bytes[5] = mac & 0xFF;
    }
    memcpy(s->mac_addr, mac_bytes, 6);

    /* EEPROM init */
    e1000e_eeprom_init(s);

    /* Network attach */
    s->nic = network_attach(s, s->mac_addr, e1000e_do_receive, e1000e_set_link_status);

    /* Timers */
    timer_add(&s->mit_timer, e1000e_mit_timer_cb, s, 0);
    timer_add(&s->autoneg_timer, e1000e_autoneg_timer_cb, s, 0);
    timer_add(&s->pci_timer, e1000e_pci_timer_cb, s, 0);
    timer_on_auto(&s->pci_timer, 1000000.0 / (double) cpu_pci_speed);

    return s;
}

static void
e1000e_close(void *priv)
{
    free(priv);
}

/*
 * ========================================================================
 *  Device config and registration
 * ========================================================================
 */
// clang-format off
static const device_config_t e1000e_config[] = {
    {
        .name           = "mac",
        .description    = "MAC Address",
        .type           = CONFIG_MAC,
        .default_string = NULL,
        .default_int    = -1,
        .file_filter    = NULL,
        .spinner        = { 0 },
        .selection      = { { 0 } },
        .bios           = { { 0 } }
    },
    { .name = "", .description = "", .type = CONFIG_END }
};
// clang-format on

const device_t intel_e1000e_device = {
    .name          = "Intel PRO/1000 CT Desktop (82574L)",
    .internal_name = "e1000e",
    .flags         = DEVICE_PCI,
    .local         = 0,
    .init          = e1000e_init,
    .close         = e1000e_close,
    .reset         = e1000e_reset,
    .available     = NULL,
    .speed_changed = NULL,
    .force_redraw  = NULL,
    .config        = e1000e_config
};

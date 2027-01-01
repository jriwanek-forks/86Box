/*
 * 86Box    A hypervisor and IBM PC system emulator that specializes in
 *          running old operating systems and software designed for IBM
 *          PC systems and compatibles from 1981 through fairly recent
 *          system designs based on the PCI bus.
 *
 *          This file is part of the 86Box distribution.
 *
 *          Intel PRO/1000 (82540EM) Gigabit Ethernet NIC emulation.
 *
 *          Based on the QEMU e1000 implementation and Intel 8254x
 *          Software Developer's Manual.
 *
 * Authors: Nir Peleg (QEMU original),
 *          Dan Aloni (QEMU original),
 *          Antony T Curtis (QEMU original),
 *          Cacodemon345 (86Box port),
 *
 *          Copyright 2004-2024 QEMU contributors.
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
#ifdef ENABLE_E1000_LOG
int e1000_do_log = ENABLE_E1000_LOG;

static void
e1000_log(const char *fmt, ...)
{
    va_list ap;
    if (e1000_do_log) {
        va_start(ap, fmt);
        pclog_ex(fmt, ap);
        va_end(ap);
    }
}
#else
#    define e1000_log(fmt, ...)
#endif

/* PCI Device IDs */
#define E1000_VENDOR_ID         0x8086
#define E1000_DEV_ID_82540EM    0x100E
#define E1000_DEV_ID_82544GC    0x100C
#define E1000_DEV_ID_82545EM    0x100F

/* BAR sizes */
#define E1000_IOPORT_SIZE  0x40
#define E1000_MMIO_SIZE    0x20000  /* 128 KiB */

/* Register space */
#define E1000_MAC_REG_COUNT 0x8000
#define E1000_PHY_REG_COUNT 0x20
#define E1000_EEPROM_SIZE   64

/* Maximum TX data buffer */
#define E1000_TX_DATA_SIZE  0x10000

/* ETHERNET */
#define ETH_ALEN            6
#define ETH_HLEN            14
#define ETH_ZLEN            60
#define ETH_FCS_LEN         4
#define ETH_MAX_PKT         1518
#define ETH_P_VLAN          0x8100

/*
 * ========================================================================
 *  Register offsets (from Intel 8254x SDM)
 * ========================================================================
 */

/* DWORD-indexed register offsets divided by 4 */
#define CTRL     (0x00000 >> 2)
#define STATUS   (0x00008 >> 2)
#define EECD     (0x00010 >> 2)
#define EERD     (0x00014 >> 2)
#define CTRL_EXT (0x00018 >> 2)
#define MDIC     (0x00020 >> 2)
#define FCAL     (0x00028 >> 2)
#define FCAH     (0x0002C >> 2)
#define FCT      (0x00030 >> 2)
#define VET      (0x00038 >> 2)
#define ICR      (0x000C0 >> 2)
#define ICS      (0x000C8 >> 2)
#define IMS      (0x000D0 >> 2)
#define IMC      (0x000D8 >> 2)
#define RCTL     (0x00100 >> 2)
#define TCTL     (0x00400 >> 2)
#define TIPG     (0x00410 >> 2)
#define LEDCTL   (0x00E00 >> 2)
#define PBA      (0x01000 >> 2)
#define FCRTL    (0x02160 >> 2)
#define FCRTH    (0x02168 >> 2)
#define RDFH     (0x02410 >> 2)
#define RDFT     (0x02418 >> 2)
#define RDFHS    (0x02420 >> 2)
#define RDFTS    (0x02428 >> 2)
#define RDFPC    (0x02430 >> 2)
#define TDFH     (0x03410 >> 2)
#define TDFT     (0x03418 >> 2)
#define TDFHS    (0x03420 >> 2)
#define TDFTS    (0x03428 >> 2)
#define TDFPC    (0x03430 >> 2)

/* Descriptor ring registers */
#define RDBAL (0x02800 >> 2)
#define RDBAH (0x02804 >> 2)
#define RDLEN (0x02808 >> 2)
#define RDH   (0x02810 >> 2)
#define RDT   (0x02818 >> 2)
#define RDTR  (0x02820 >> 2)
#define RADV  (0x0282C >> 2)

#define TDBAL (0x03800 >> 2)
#define TDBAH (0x03804 >> 2)
#define TDLEN (0x03808 >> 2)
#define TDH   (0x03810 >> 2)
#define TDT   (0x03818 >> 2)
#define TIDV  (0x03820 >> 2)
#define TADV  (0x0382C >> 2)

#define TXDCTL (0x03828 >> 2)
#define ITR    (0x000C4 >> 2)

/* Statistics registers (R/clr) */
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

/* Checksum, Multicast/Unicast Tables */
#define RXCSUM (0x05000 >> 2)
#define MTA    (0x05200 >> 2)  /* Multicast Table Array (128 dwords) */
#define RA     (0x05400 >> 2)  /* Receive Address (32 dwords: 16 entries x 2 dwords) */
#define VFTA   (0x05600 >> 2)  /* VLAN Filter Table Array (128 dwords) */

/* Wake-up */
#define WUC   (0x05800 >> 2)
#define WUFC  (0x05808 >> 2)
#define WUS   (0x05810 >> 2)
#define MANC  (0x05820 >> 2)
#define IPAV  (0x05838 >> 2)
#define IP4AT (0x05840 >> 2)
#define IP6AT (0x05880 >> 2)
#define WUPM  (0x05A00 >> 2)

/* Software */
#define SWSM  (0x05B50 >> 2)
#define FWSM  (0x05B54 >> 2)

/* Flexible Filters */
#define FFMT (0x09000 >> 2)
#define FFVT (0x09400 >> 2)
#define FFLT (0x05028 >> 2)   /* Flexible Filter Length Table */

/* Packet Buffer Memory (alias) */
#define PBM (0x10000 >> 2)

/* Internal FIFO head/tail aliases */
#define AIT (0x00458 >> 2)

/*
 * ========================================================================
 *  Register bit definitions
 * ========================================================================
 */

/* Device Control (CTRL) */
#define E1000_CTRL_FD       0x00000001
#define E1000_CTRL_LRST     0x00000008
#define E1000_CTRL_ASDE     0x00000020
#define E1000_CTRL_SLU      0x00000040
#define E1000_CTRL_ILOS     0x00000080
#define E1000_CTRL_SPD_10   0x00000000
#define E1000_CTRL_SPD_100  0x00000100
#define E1000_CTRL_SPD_1000 0x00000200
#define E1000_CTRL_FRCSPD   0x00000800
#define E1000_CTRL_FRCDPX   0x00001000
#define E1000_CTRL_SWDPIN0  0x00040000
#define E1000_CTRL_SWDPIN1  0x00080000
#define E1000_CTRL_SWDPIN2  0x00100000
#define E1000_CTRL_SWDPIN3  0x00200000
#define E1000_CTRL_RST      0x04000000
#define E1000_CTRL_RFCE     0x08000000
#define E1000_CTRL_TFCE     0x10000000
#define E1000_CTRL_VME      0x40000000
#define E1000_CTRL_PHY_RST  0x80000000

/* Device Status */
#define E1000_STATUS_FD         0x00000001
#define E1000_STATUS_LU         0x00000002
#define E1000_STATUS_SPEED_10   0x00000000
#define E1000_STATUS_SPEED_100  0x00000040
#define E1000_STATUS_SPEED_1000 0x00000080
#define E1000_STATUS_ASDV       (3 << 8)
#define E1000_STATUS_MTXCKOK    (1 << 10)
#define E1000_STATUS_PHYRA      0x00000400
#define E1000_STATUS_GIO_MASTER_ENABLE 0x00080000

/* EEPROM Control (EECD) */
#define E1000_EECD_SK       0x00000001
#define E1000_EECD_CS       0x00000002
#define E1000_EECD_DI       0x00000004
#define E1000_EECD_DO       0x00000008
#define E1000_EECD_FWE_MASK 0x00000030
#define E1000_EECD_FWE_DIS  0x00000010
#define E1000_EECD_FWE_EN   0x00000020
#define E1000_EECD_REQ      0x00000040
#define E1000_EECD_GNT      0x00000080
#define E1000_EECD_PRES     0x00000100
#define E1000_EECD_SIZE     0x00000200

/* EEPROM Read (EERD) */
#define E1000_EEPROM_RW_REG_START  1
#define E1000_EEPROM_RW_REG_DONE   0x10
#define E1000_EEPROM_RW_REG_DATA   16
#define E1000_EEPROM_RW_ADDR_SHIFT 8

/* EEPROM commands (Microwire) */
#define EEPROM_READ_OPCODE_MICROWIRE 0x6
#define EEPROM_CHECKSUM_REG          0x3F
#define EEPROM_SUM                   0xBABA

/* MDI Control (MDIC) */
#define E1000_MDIC_DATA_MASK  0x0000FFFF
#define E1000_MDIC_REG_MASK   0x001F0000
#define E1000_MDIC_REG_SHIFT  16
#define E1000_MDIC_PHY_MASK   0x03E00000
#define E1000_MDIC_PHY_SHIFT  21
#define E1000_MDIC_OP_WRITE   0x04000000
#define E1000_MDIC_OP_READ    0x08000000
#define E1000_MDIC_READY      0x10000000
#define E1000_MDIC_INT_EN     0x20000000
#define E1000_MDIC_ERROR      0x40000000

/* Interrupt Cause bits */
#define E1000_ICR_TXDW    0x00000001
#define E1000_ICR_TXQE    0x00000002
#define E1000_ICR_LSC     0x00000004
#define E1000_ICR_RXSEQ   0x00000008
#define E1000_ICR_RXDMT0  0x00000010
#define E1000_ICR_RXO     0x00000040
#define E1000_ICR_RXT0    0x00000080
#define E1000_ICR_MDAC    0x00000200
#define E1000_ICR_SRPD    0x00010000

/* Receive Control (RCTL) */
#define E1000_RCTL_EN        0x00000002
#define E1000_RCTL_SBP       0x00000004
#define E1000_RCTL_UPE       0x00000008
#define E1000_RCTL_MPE       0x00000010
#define E1000_RCTL_LPE       0x00000020
#define E1000_RCTL_LBM_NO    0x00000000
#define E1000_RCTL_LBM_MAC   0x00000040
#define E1000_RCTL_RDMTS_HALF  0x00000000
#define E1000_RCTL_RDMTS_QUAT  0x00000100
#define E1000_RCTL_RDMTS_EIGTH 0x00000200
#define E1000_RCTL_MO_SHIFT   12
#define E1000_RCTL_BAM        0x00008000
#define E1000_RCTL_SZ_2048    0x00000000
#define E1000_RCTL_SZ_1024    0x00010000
#define E1000_RCTL_SZ_512     0x00020000
#define E1000_RCTL_SZ_256     0x00030000
#define E1000_RCTL_SZ_16384   0x00010000
#define E1000_RCTL_SZ_8192    0x00020000
#define E1000_RCTL_SZ_4096    0x00030000
#define E1000_RCTL_VFE        0x00040000
#define E1000_RCTL_BSEX       0x02000000
#define E1000_RCTL_SECRC      0x04000000

/* Transmit Control (TCTL) */
#define E1000_TCTL_EN   0x00000002
#define E1000_TCTL_PSP  0x00000008

/* TX Descriptor bits */
#define E1000_TXD_DTYP_D    0x00100000
#define E1000_TXD_CMD_EOP   0x01000000
#define E1000_TXD_CMD_IFCS  0x02000000
#define E1000_TXD_CMD_RS    0x08000000
#define E1000_TXD_CMD_RPS   0x10000000
#define E1000_TXD_CMD_DEXT  0x20000000
#define E1000_TXD_CMD_VLE   0x40000000
#define E1000_TXD_CMD_IDE   0x80000000
#define E1000_TXD_CMD_TSE   0x04000000
#define E1000_TXD_STAT_DD   0x00000001
#define E1000_TXD_STAT_EC   0x00000002
#define E1000_TXD_STAT_LC   0x00000004
#define E1000_TXD_STAT_TU   0x00000008
#define E1000_TXD_POPTS_IXSM 0x01
#define E1000_TXD_POPTS_TXSM 0x02

/* RX Descriptor status bits */
#define E1000_RXD_STAT_DD    0x01
#define E1000_RXD_STAT_EOP   0x02
#define E1000_RXD_STAT_IXSM  0x04
#define E1000_RXD_STAT_VP    0x08

/* Receive Address High valid */
#define E1000_RAH_AV 0x80000000

/* MII PHY registers */
#define MII_BMCR      0x00
#define MII_BMSR      0x01
#define MII_PHYID1    0x02
#define MII_PHYID2    0x03
#define MII_ANAR      0x04
#define MII_ANLPAR    0x05
#define MII_ANER      0x06
#define MII_CTRL1000  0x09
#define MII_STAT1000  0x0A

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

/* MANC bits */
#define E1000_MANC_EN_MNG2HOST 0x00200000
#define E1000_MANC_RCV_TCO_EN  0x00020000
#define E1000_MANC_ARP_EN      0x00002000
#define E1000_MANC_0298_EN     0x00000200
#define E1000_MANC_RMCP_EN     0x00000100

/* Multicast Table Array size */
#define E1000_MC_TBL_SIZE        128
#define E1000_VLAN_FILTER_TBL_SIZE 128

/* M88E1000 PHY extended registers */
#define M88E1000_PHY_SPEC_CTRL      0x10
#define M88E1000_PHY_SPEC_STATUS    0x11
#define M88E1000_EXT_PHY_SPEC_CTRL  0x14
#define M88E1000_RX_ERR_CNTR        0x15

/* PHY ID2 constants */
#define E1000_PHY_ID2_82544x         0x0C30
#define E1000_PHY_ID2_8254xx_DEFAULT 0x0C20

/* MII ANAR/ANLPAR bits */
#define MII_ANAR_CSMACD    0x0001
#define MII_ANAR_10        0x0020
#define MII_ANAR_10FD      0x0040
#define MII_ANAR_TX        0x0080
#define MII_ANAR_TXFD      0x0100
#define MII_ANAR_PAUSE     0x0400
#define MII_ANAR_PAUSE_ASYM 0x0800

#define MII_ANLPAR_10   0x0020
#define MII_ANLPAR_10FD 0x0040
#define MII_ANLPAR_TX   0x0080
#define MII_ANLPAR_TXFD 0x0100

/* MII 1000BASE-T */
#define MII_CTRL1000_FULL    0x0200
#define MII_CTRL1000_PORT    0x0400
#define MII_CTRL1000_MASTER  0x0800
#define MII_STAT1000_HALF    0x0400
#define MII_STAT1000_FULL    0x0800
#define MII_STAT1000_ROK     0x2000
#define MII_STAT1000_LOK     0x4000

/*
 * ========================================================================
 *  Descriptor structures
 * ========================================================================
 */

/* Legacy TX descriptor */
struct e1000_tx_desc {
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
struct e1000_context_desc {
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
struct e1000_rx_desc {
    uint64_t buffer_addr;
    uint16_t length;
    uint16_t csum;
    uint8_t  status;
    uint8_t  errors;
    uint16_t special;
};

/* TX offload context properties */
typedef struct e1000_txd_props {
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
} e1000_txd_props;

/*
 * ========================================================================
 *  Device variants table
 * ========================================================================
 */
typedef struct E1000Variant {
    const char *name;
    const char *internal_name;
    uint16_t    device_id;
    uint8_t     revision;
    uint16_t    phy_id2;
} E1000Variant;

static const E1000Variant e1000_variants[] = {
    {
        .name          = "Intel PRO/1000 MT Desktop (82540EM)",
        .internal_name = "e1000",
        .device_id     = E1000_DEV_ID_82540EM,
        .revision      = 0x03,
        .phy_id2       = E1000_PHY_ID2_8254xx_DEFAULT,
    },
    {
        .name          = "Intel PRO/1000 T Server (82544GC)",
        .internal_name = "e1000_82544gc",
        .device_id     = E1000_DEV_ID_82544GC,
        .revision      = 0x03,
        .phy_id2       = E1000_PHY_ID2_82544x,
    },
    {
        .name          = "Intel PRO/1000 MT Server (82545EM)",
        .internal_name = "e1000_82545em",
        .device_id     = E1000_DEV_ID_82545EM,
        .revision      = 0x03,
        .phy_id2       = E1000_PHY_ID2_8254xx_DEFAULT,
    },
};

#define E1000_NUM_VARIANTS (sizeof(e1000_variants) / sizeof(e1000_variants[0]))

/*
 * ========================================================================
 *  Device state
 * ========================================================================
 */
typedef struct E1000State {
    /* PCI */
    uint8_t       pci_conf[256];
    uint8_t       pci_slot;
    int           irq_state;
    mem_mapping_t bar_mem;
    uint32_t      mem_base;
    uint16_t      io_base;

    /* Device variant info */
    int           variant;

    /* Instance tracking */
    int           inst;

    /* MAC register file */
    uint32_t      mac_reg[E1000_MAC_REG_COUNT];

    /* PHY registers */
    uint16_t      phy_reg[E1000_PHY_REG_COUNT];

    /* EEPROM */
    uint16_t      eeprom_data[E1000_EEPROM_SIZE];
    struct {
        uint32_t val_in;
        uint16_t bitnum_in;
        uint16_t bitnum_out;
        uint16_t reading;
        uint32_t old_eecd;
    } eecd_state;

    /* RX state */
    uint32_t      rxbuf_size;
    uint32_t      rxbuf_min_shift;

    /* TX state */
    struct {
        unsigned char header[256];
        unsigned char vlan_header[4];
        unsigned char vlan[4];
        unsigned char data[E1000_TX_DATA_SIZE];
        uint16_t      size;
        unsigned char vlan_needed;
        unsigned char sum_needed;
        bool          cptse;
        e1000_txd_props props;
        e1000_txd_props tso_props;
        uint16_t      tso_frames;
        bool          busy;
    } tx;

    /* Interrupt mitigation */
    pc_timer_t    mit_timer;
    bool          mit_timer_on;
    bool          mit_irq_level;
    uint32_t      mit_ide;

    /* Autoneg timer */
    pc_timer_t    autoneg_timer;

    /* Network */
    netcard_t    *nic;
    uint8_t       mac_addr[6];

    /* PCI timer */
    pc_timer_t    pci_timer;
} E1000State;

/*
 * ========================================================================
 *  PHY register init table
 * ========================================================================
 */
static const uint16_t phy_reg_init[E1000_PHY_REG_COUNT] = {
    [MII_BMCR] = MII_BMCR_SPEED1000 | MII_BMCR_FD | MII_BMCR_AUTOEN,
    [MII_BMSR] = MII_BMSR_EXTCAP | MII_BMSR_LINK_ST | MII_BMSR_AUTONEG |
                 MII_BMSR_MFPS | MII_BMSR_EXTSTAT |
                 MII_BMSR_10T_HD | MII_BMSR_10T_FD |
                 MII_BMSR_100TX_HD | MII_BMSR_100TX_FD,
    [MII_PHYID1] = 0x0141,
    [MII_PHYID2] = 0x0000, /* filled at reset based on variant */
    [MII_ANAR] = MII_ANAR_CSMACD | MII_ANAR_10 | MII_ANAR_10FD |
                 MII_ANAR_TX | MII_ANAR_TXFD |
                 MII_ANAR_PAUSE | MII_ANAR_PAUSE_ASYM,
    [MII_ANLPAR] = MII_ANLPAR_10 | MII_ANLPAR_10FD |
                   MII_ANLPAR_TX | MII_ANLPAR_TXFD,
    [MII_CTRL1000] = MII_CTRL1000_FULL | MII_CTRL1000_PORT | MII_CTRL1000_MASTER,
    [MII_STAT1000] = MII_STAT1000_HALF | MII_STAT1000_FULL |
                     MII_STAT1000_ROK | MII_STAT1000_LOK,
    [M88E1000_PHY_SPEC_CTRL] = 0x0360,
    [M88E1000_PHY_SPEC_STATUS] = 0xAC00,
    [M88E1000_EXT_PHY_SPEC_CTRL] = 0x0D60,
};

/*
 * ========================================================================
 *  MAC register init values
 * ========================================================================
 */
static const uint32_t mac_reg_init[] = {
    [PBA] = 0x00100030,
    [LEDCTL] = 0x602,
    [CTRL] = E1000_CTRL_SWDPIN2 | E1000_CTRL_SWDPIN0 |
             E1000_CTRL_SPD_1000 | E1000_CTRL_SLU,
    [STATUS] = 0x80000000 | E1000_STATUS_GIO_MASTER_ENABLE |
               E1000_STATUS_ASDV | E1000_STATUS_MTXCKOK |
               E1000_STATUS_SPEED_1000 | E1000_STATUS_FD |
               E1000_STATUS_LU,
    [MANC] = E1000_MANC_EN_MNG2HOST | E1000_MANC_RCV_TCO_EN |
             E1000_MANC_ARP_EN | E1000_MANC_0298_EN |
             E1000_MANC_RMCP_EN,
};

/*
 * ========================================================================
 *  EEPROM template
 * ========================================================================
 */
static const uint16_t e1000_eeprom_template[E1000_EEPROM_SIZE] = {
    0x0000, 0x0000, 0x0000, 0x0000, 0xFFFF, 0x0000, 0x0000, 0x0000,
    0x3000, 0x1000, 0x6403, 0x0000, 0x8086, 0x0000, 0x8086, 0x3040,
    0x0008, 0x2000, 0x7E14, 0x0048, 0x1000, 0x00D8, 0x0000, 0x2700,
    0x6CC9, 0x3150, 0x0722, 0x040B, 0x0984, 0x0000, 0xC000, 0x0706,
    0x1008, 0x0000, 0x0F04, 0x7FFF, 0x4D01, 0xFFFF, 0xFFFF, 0xFFFF,
    0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF,
    0x0100, 0x4000, 0x121C, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF,
    0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0x0000,
};

/*
 * ========================================================================
 *  PHY register capability table
 * ========================================================================
 */
enum { PHY_R = 1, PHY_W = 2, PHY_RW = 3 };

static const uint8_t phy_regcap[E1000_PHY_REG_COUNT] = {
    [MII_BMCR]   = PHY_RW,
    [MII_BMSR]   = PHY_R,
    [MII_PHYID1] = PHY_R,
    [MII_PHYID2] = PHY_R,
    [MII_ANAR]   = PHY_RW,
    [MII_ANLPAR] = PHY_R,
    [MII_ANER]   = PHY_R,
    [MII_CTRL1000] = PHY_RW,
    [MII_STAT1000] = PHY_R,
    [M88E1000_PHY_SPEC_CTRL] = PHY_RW,
    [M88E1000_PHY_SPEC_STATUS] = PHY_R,
    [M88E1000_RX_ERR_CNTR] = PHY_R,
    [M88E1000_EXT_PHY_SPEC_CTRL] = PHY_RW,
};

/*
 * ========================================================================
 *  Forward declarations
 * ========================================================================
 */
static void e1000_set_ics(E1000State *s, uint32_t val);
static void e1000_update_irq(E1000State *s);
static void e1000_start_xmit(E1000State *s);
static int  e1000_do_receive(void *priv, uint8_t *buf, int size_);

/* Helper to get the variant info */
static const E1000Variant *
e1000_get_variant(const E1000State *s)
{
    return &e1000_variants[s->variant];
}

/*
 * ========================================================================
 *  Interrupt handling
 * ========================================================================
 */
static inline void
mit_update_delay(uint32_t *curr, uint32_t value)
{
    if (value && (*curr == 0 || value < *curr))
        *curr = value;
}

static void
e1000_set_interrupt_cause(E1000State *s, uint32_t val)
{
    uint32_t pending_ints;
    uint32_t mit_delay;

    s->mac_reg[ICR] = val;
    s->mac_reg[ICS] = val;  /* ICS mirrors ICR */

    pending_ints = s->mac_reg[IMS] & s->mac_reg[ICR];

    if (!s->mit_irq_level && pending_ints) {
        if (s->mit_timer_on)
            return;

        mit_delay = 0;
        if (s->mit_ide && (pending_ints & (E1000_ICR_TXQE | E1000_ICR_TXDW)))
            mit_update_delay(&mit_delay, s->mac_reg[TADV] * 4);
        if (s->mac_reg[RDTR] && (pending_ints & E1000_ICR_RXT0))
            mit_update_delay(&mit_delay, s->mac_reg[RADV] * 4);
        mit_update_delay(&mit_delay, s->mac_reg[ITR]);

        /* Intel guarantees max 7813 interrupts/sec → min 500 * 256ns */
        if (mit_delay < 500)
            mit_delay = 500;

        s->mit_timer_on = true;
        timer_on_auto(&s->mit_timer, (double) mit_delay * 256.0 / 1000.0);
        s->mit_ide = 0;
    }

    s->mit_irq_level = (pending_ints != 0);
    if (s->mit_irq_level)
        pci_set_irq(s->pci_slot, PCI_INTA, &s->irq_state);
    else
        pci_clear_irq(s->pci_slot, PCI_INTA, &s->irq_state);
}

static void
e1000_mit_timer_cb(void *priv)
{
    E1000State *s = (E1000State *) priv;
    s->mit_timer_on = false;
    e1000_set_interrupt_cause(s, s->mac_reg[ICR]);
}

static void
e1000_set_ics(E1000State *s, uint32_t val)
{
    e1000_set_interrupt_cause(s, val | s->mac_reg[ICR]);
}

/*
 * ========================================================================
 *  Link / Autonegotiation
 * ========================================================================
 */
static void
e1000_link_up(E1000State *s)
{
    s->mac_reg[STATUS] |= E1000_STATUS_LU;
    s->phy_reg[MII_BMSR] |= MII_BMSR_LINK_ST;
    s->phy_reg[MII_BMSR] |= MII_BMSR_AN_COMP;
}

static void
e1000_autoneg_timer_cb(void *priv)
{
    E1000State *s = (E1000State *) priv;
    if (s->nic) {
        e1000_link_up(s);
        e1000_set_ics(s, E1000_ICR_LSC);
    }
}

static int
e1000_set_link_status(void *priv, uint32_t link_state)
{
    E1000State *s = (E1000State *) priv;
    uint32_t old_status = s->mac_reg[STATUS];

    if (link_state & NET_LINK_DOWN) {
        s->mac_reg[STATUS] &= ~E1000_STATUS_LU;
        s->phy_reg[MII_BMSR] &= ~MII_BMSR_LINK_ST;
        s->phy_reg[MII_BMSR] &= ~MII_BMSR_AN_COMP;
    } else {
        if (s->phy_reg[MII_BMCR] & MII_BMCR_AUTOEN) {
            /* restart auto-negotiation */
            s->phy_reg[MII_BMSR] &= ~MII_BMSR_AN_COMP;
            timer_on_auto(&s->autoneg_timer, 500000.0); /* 500ms */
        } else {
            e1000_link_up(s);
        }
    }

    if (s->mac_reg[STATUS] != old_status)
        e1000_set_ics(s, E1000_ICR_LSC);

    return 0;
}

/*
 * ========================================================================
 *  PHY / MDIC
 * ========================================================================
 */
static void
e1000_set_phy_ctrl(E1000State *s, uint16_t val)
{
    s->phy_reg[MII_BMCR] = val & ~(0x3F | MII_BMCR_RESET | MII_BMCR_ANRESTART);

    if ((val & MII_BMCR_AUTOEN) && (val & MII_BMCR_ANRESTART)) {
        s->phy_reg[MII_BMSR] &= ~MII_BMSR_AN_COMP;
        s->mac_reg[STATUS] &= ~E1000_STATUS_LU;
        timer_on_auto(&s->autoneg_timer, 500000.0);
    }
}

static void
e1000_set_mdic(E1000State *s, uint32_t val)
{
    uint32_t data = val & E1000_MDIC_DATA_MASK;
    uint32_t addr = (val & E1000_MDIC_REG_MASK) >> E1000_MDIC_REG_SHIFT;

    if (((val & E1000_MDIC_PHY_MASK) >> E1000_MDIC_PHY_SHIFT) != 1) {
        val = s->mac_reg[MDIC] | E1000_MDIC_ERROR;
    } else if (val & E1000_MDIC_OP_READ) {
        if (!(phy_regcap[addr] & PHY_R)) {
            val |= E1000_MDIC_ERROR;
        } else {
            val = (val ^ data) | s->phy_reg[addr];
        }
    } else if (val & E1000_MDIC_OP_WRITE) {
        if (!(phy_regcap[addr] & PHY_W)) {
            val |= E1000_MDIC_ERROR;
        } else {
            if (addr == MII_BMCR)
                e1000_set_phy_ctrl(s, (uint16_t) data);
            else
                s->phy_reg[addr] = (uint16_t) data;
        }
    }

    s->mac_reg[MDIC] = val | E1000_MDIC_READY;
    if (val & E1000_MDIC_INT_EN)
        e1000_set_ics(s, E1000_ICR_MDAC);
}

/*
 * ========================================================================
 *  EEPROM
 * ========================================================================
 */
static uint32_t
e1000_get_eecd(E1000State *s)
{
    uint32_t ret = E1000_EECD_PRES | E1000_EECD_GNT | s->eecd_state.old_eecd;

    if (!s->eecd_state.reading ||
        ((s->eeprom_data[(s->eecd_state.bitnum_out >> 4) & 0x3F] >>
          ((s->eecd_state.bitnum_out & 0xF) ^ 0xF)) & 1))
        ret |= E1000_EECD_DO;

    return ret;
}

static void
e1000_set_eecd(E1000State *s, uint32_t val)
{
    uint32_t oldval = s->eecd_state.old_eecd;

    s->eecd_state.old_eecd = val & (E1000_EECD_SK | E1000_EECD_CS |
                                     E1000_EECD_DI | E1000_EECD_FWE_MASK |
                                     E1000_EECD_REQ);
    if (!(E1000_EECD_CS & val))
        return;

    if (E1000_EECD_CS & (val ^ oldval)) {
        s->eecd_state.val_in = 0;
        s->eecd_state.bitnum_in = 0;
        s->eecd_state.bitnum_out = 0;
        s->eecd_state.reading = 0;
    }

    if (!(E1000_EECD_SK & (val ^ oldval)))
        return;

    if (!(E1000_EECD_SK & val)) {
        s->eecd_state.bitnum_out++;
        return;
    }

    s->eecd_state.val_in <<= 1;
    if (val & E1000_EECD_DI)
        s->eecd_state.val_in |= 1;

    if (++s->eecd_state.bitnum_in == 9 && !s->eecd_state.reading) {
        s->eecd_state.bitnum_out = ((s->eecd_state.val_in & 0x3F) << 4) - 1;
        s->eecd_state.reading = (((s->eecd_state.val_in >> 6) & 7) ==
                                 EEPROM_READ_OPCODE_MICROWIRE);
    }
}

static uint32_t
e1000_flash_eerd_read(E1000State *s)
{
    unsigned int index;
    uint32_t r = s->mac_reg[EERD] & ~E1000_EEPROM_RW_REG_START;

    if (!(s->mac_reg[EERD] & E1000_EEPROM_RW_REG_START))
        return s->mac_reg[EERD];

    index = r >> E1000_EEPROM_RW_ADDR_SHIFT;
    if (index > EEPROM_CHECKSUM_REG)
        return E1000_EEPROM_RW_REG_DONE | r;

    return (s->eeprom_data[index] << E1000_EEPROM_RW_REG_DATA) |
           E1000_EEPROM_RW_REG_DONE | r;
}

/*
 * ========================================================================
 *  EEPROM initialization
 * ========================================================================
 */
static void
e1000_eeprom_init(E1000State *s)
{
    const E1000Variant *v = e1000_get_variant(s);

    memcpy(s->eeprom_data, e1000_eeprom_template, sizeof(s->eeprom_data));

    /* Store device ID in EEPROM */
    s->eeprom_data[11] = v->device_id;
    s->eeprom_data[13] = v->device_id;

    /* Store MAC address in EEPROM words 0-2 */
    s->eeprom_data[0] = s->mac_addr[0] | ((uint16_t) s->mac_addr[1] << 8);
    s->eeprom_data[1] = s->mac_addr[2] | ((uint16_t) s->mac_addr[3] << 8);
    s->eeprom_data[2] = s->mac_addr[4] | ((uint16_t) s->mac_addr[5] << 8);

    /* Recalculate checksum */
    uint32_t csum = 0;
    for (int i = 0; i < EEPROM_CHECKSUM_REG; i++)
        csum += s->eeprom_data[i];
    s->eeprom_data[EEPROM_CHECKSUM_REG] = (uint16_t)(EEPROM_SUM - csum);
}

/*
 * ========================================================================
 *  RX buffer size calculation
 * ========================================================================
 */
static uint32_t
e1000_rxbufsize(uint32_t rctl)
{
    rctl &= E1000_RCTL_BSEX | E1000_RCTL_SZ_16384;
    switch (rctl) {
        case E1000_RCTL_BSEX | E1000_RCTL_SZ_16384: return 16384;
        case E1000_RCTL_BSEX | E1000_RCTL_SZ_8192:  return 8192;
        case E1000_RCTL_BSEX | E1000_RCTL_SZ_4096:  return 4096;
        case E1000_RCTL_SZ_1024:  return 1024;
        case E1000_RCTL_SZ_512:   return 512;
        case E1000_RCTL_SZ_256:   return 256;
        default: return 2048;
    }
}

/*
 * ========================================================================
 *  RX multicast group filter (CRC-based hash)
 * ========================================================================
 */
static uint32_t
e1000_net_crc32_le(const uint8_t *p, int len)
{
    uint32_t crc = 0xFFFFFFFF;
    for (int i = 0; i < len; i++) {
        uint8_t b = p[i];
        for (int j = 0; j < 8; j++) {
            int carry = (crc & 1) ^ (b & 1);
            crc >>= 1;
            b >>= 1;
            if (carry)
                crc ^= 0xEDB88320;
        }
    }
    return crc;
}

static bool
e1000_rx_group_filter(E1000State *s, const uint8_t *buf)
{
    static const uint8_t bcast[ETH_ALEN] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };

    /* Promiscuous */
    if (s->mac_reg[RCTL] & E1000_RCTL_UPE)
        return true;

    /* Broadcast */
    if (!memcmp(buf, bcast, ETH_ALEN)) {
        if (s->mac_reg[RCTL] & E1000_RCTL_BAM)
            return true;
        return false;
    }

    /* Multicast */
    if (buf[0] & 0x01) {
        if (s->mac_reg[RCTL] & E1000_RCTL_MPE)
            return true;

        /* MTA hash lookup */
        uint32_t mta_shift = (s->mac_reg[RCTL] >> E1000_RCTL_MO_SHIFT) & 3;
        uint32_t f = e1000_net_crc32_le(buf, ETH_ALEN);
        f = ((f >> (26 - (mta_shift << 1))) & 0x00000FFF);
        if (s->mac_reg[MTA + (f >> 5)] & (1 << (f & 0x1F)))
            return true;
        return false;
    }

    /* Unicast: check RA table */
    for (int i = 0; i < 16; i++) {
        uint32_t ral = s->mac_reg[RA + i * 2];
        uint32_t rah = s->mac_reg[RA + i * 2 + 1];
        if (!(rah & E1000_RAH_AV))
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

/*
 * ========================================================================
 *  VLAN filter
 * ========================================================================
 */
static bool
e1000_is_vlan_packet(const uint8_t *buf, uint16_t vet)
{
    return (buf[12] == (uint8_t)(vet >> 8)) && (buf[13] == (uint8_t)vet);
}

static bool
e1000_rx_vlan_filter(E1000State *s, const uint8_t *buf)
{
    if (!(s->mac_reg[RCTL] & E1000_RCTL_VFE))
        return true;

    if (!e1000_is_vlan_packet(buf, (uint16_t) s->mac_reg[VET]))
        return true;

    uint16_t vid = (buf[14] << 8 | buf[15]) & 0x0FFF;
    return s->mac_reg[VFTA + (vid >> 5)] & (1 << (vid & 0x1F));
}

/*
 * ========================================================================
 *  Statistics helpers
 * ========================================================================
 */
static inline void
e1000_inc_reg(E1000State *s, int reg)
{
    if (s->mac_reg[reg] != 0xFFFFFFFF)
        s->mac_reg[reg]++;
}

static inline void
e1000_grow_8reg(E1000State *s, int lo_reg, uint32_t addend)
{
    uint64_t val = (uint64_t) s->mac_reg[lo_reg] + (uint64_t) s->mac_reg[lo_reg + 1] * 0x100000000ULL;
    val += addend;
    s->mac_reg[lo_reg] = (uint32_t) val;
    s->mac_reg[lo_reg + 1] = (uint32_t)(val >> 32);
}

static void
e1000_update_rx_stats(E1000State *s, int size, int total_size)
{
    static const int regs[] = { PRC64, PRC127, PRC255, PRC511, PRC1023, PRC1522 };
    static const int sizes[] = { 64, 127, 255, 511, 1023, 1522 };

    e1000_inc_reg(s, TPR);
    e1000_inc_reg(s, GPRC);
    e1000_grow_8reg(s, TORL, total_size);
    e1000_grow_8reg(s, GORCL, total_size);

    for (int i = 0; i < 6; i++) {
        if (size <= sizes[i]) {
            e1000_inc_reg(s, regs[i]);
            break;
        }
    }
}

static void
e1000_update_tx_stats(E1000State *s, int size)
{
    static const int regs[] = { PTC64, PTC127, PTC255, PTC511, PTC1023, PTC1522 };
    static const int sizes[] = { 64, 127, 255, 511, 1023, 1522 };

    e1000_inc_reg(s, TPT);
    e1000_inc_reg(s, GPTC);
    e1000_grow_8reg(s, TOTL, size + ETH_FCS_LEN);
    e1000_grow_8reg(s, GOTCL, size + ETH_FCS_LEN);

    for (int i = 0; i < 6; i++) {
        if (size + ETH_FCS_LEN <= sizes[i]) {
            e1000_inc_reg(s, regs[i]);
            break;
        }
    }

    /* Broadcast / Multicast counters */
    /* Handled at send time if needed */
}

/*
 * ========================================================================
 *  TX checksum helpers
 * ========================================================================
 */
static uint16_t
e1000_net_checksum(const uint8_t *data, int len)
{
    uint32_t sum = 0;
    for (int i = 0; i < len; i += 2) {
        uint16_t word;
        if (i + 1 < len)
            word = (data[i] << 8) | data[i + 1];
        else
            word = data[i] << 8;
        sum += word;
    }
    while (sum >> 16)
        sum = (sum & 0xFFFF) + (sum >> 16);
    return (uint16_t)(~sum);
}

static void
e1000_putsum(uint8_t *data, uint32_t n, uint32_t sloc, uint32_t css, uint32_t cse)
{
    uint32_t sum;

    if (cse && cse < n)
        n = cse + 1;
    if (sloc < n - 1) {
        sum = 0;
        for (uint32_t i = css; i < n; i += 2) {
            uint16_t word;
            if (i + 1 < n)
                word = ((uint16_t)data[i] << 8) | data[i + 1];
            else
                word = (uint16_t)data[i] << 8;
            sum += word;
        }
        while (sum >> 16)
            sum = (sum & 0xFFFF) + (sum >> 16);
        sum = ~sum & 0xFFFF;
        if (sum == 0)
            sum = 0xFFFF;
        data[sloc] = (uint8_t)(sum >> 8);
        data[sloc + 1] = (uint8_t)(sum & 0xFF);
    }
}

/*
 * ========================================================================
 *  TX context descriptor handling
 * ========================================================================
 */
static void
e1000_read_tx_ctx_descr(const struct e1000_context_desc *xp, e1000_txd_props *props)
{
    uint32_t cmd = le32toh(xp->cmd_and_length);
    uint32_t ts  = le32toh(xp->tcp_seg_setup.data);

    props->ipcss = xp->lower_setup.ip_fields.ipcss;
    props->ipcso = xp->lower_setup.ip_fields.ipcso;
    props->ipcse = le16toh(xp->lower_setup.ip_fields.ipcse);
    props->tucss = xp->upper_setup.tcp_fields.tucss;
    props->tucso = xp->upper_setup.tcp_fields.tucso;
    props->tucse = le16toh(xp->upper_setup.tcp_fields.tucse);
    props->paylen = cmd & 0xFFFFF;
    props->hdr_len = (ts >> 8) & 0xFF;
    props->mss = (ts >> 16) & 0xFFFF;
    props->ip  = (cmd & (1 << 25)) ? 1 : 0;   /* IP packet */
    props->tcp = (cmd & (1 << 24)) ? 1 : 0;   /* TCP packet */
}

/*
 * ========================================================================
 *  TX path
 * ========================================================================
 */
static void
e1000_send_packet(E1000State *s, const uint8_t *buf, int size)
{
    if (s->phy_reg[MII_BMCR] & MII_BMCR_LOOPBACK) {
        /* Loopback mode: feed back to receive */
        e1000_do_receive(s, (uint8_t *) buf, size);
    } else {
        network_tx(s->nic, (uint8_t *) buf, size);
    }

    e1000_update_tx_stats(s, size);
}

static void
e1000_xmit_seg(E1000State *s)
{
    struct {
        unsigned char *data;
        uint16_t      size;
    } *tp = (void *) &s->tx;  /* convenience pointer to tx state */
    e1000_txd_props *props = s->tx.cptse ? &s->tx.tso_props : &s->tx.props;

    if (s->tx.cptse) {
        /* TSO: update IP/TCP headers */
        unsigned int css = props->ipcss;
        unsigned int frames = s->tx.tso_frames;

        if (props->ip) {
            /* IPv4: patch total length and ID */
            s->tx.data[css + 2] = (uint8_t)((s->tx.size - css) >> 8);
            s->tx.data[css + 3] = (uint8_t)(s->tx.size - css);
            uint16_t ipid = ((uint16_t)s->tx.data[css + 4] << 8) | s->tx.data[css + 5];
            ipid += frames;
            s->tx.data[css + 4] = (uint8_t)(ipid >> 8);
            s->tx.data[css + 5] = (uint8_t)(ipid);
        } else {
            /* IPv6: patch payload length */
            s->tx.data[css + 4] = (uint8_t)((s->tx.size - css) >> 8);
            s->tx.data[css + 5] = (uint8_t)(s->tx.size - css);
        }

        css = props->tucss;
        if (props->tcp) {
            /* Patch sequence number */
            uint32_t sofar = frames * props->mss;
            uint32_t seq = ((uint32_t)s->tx.data[css + 4] << 24) |
                           ((uint32_t)s->tx.data[css + 5] << 16) |
                           ((uint32_t)s->tx.data[css + 6] << 8) |
                           s->tx.data[css + 7];
            seq += sofar;
            s->tx.data[css + 4] = (uint8_t)(seq >> 24);
            s->tx.data[css + 5] = (uint8_t)(seq >> 16);
            s->tx.data[css + 6] = (uint8_t)(seq >> 8);
            s->tx.data[css + 7] = (uint8_t)(seq);
            if (props->paylen - sofar > props->mss) {
                s->tx.data[css + 13] &= ~9; /* clear PSH, FIN */
            }
        }

        s->tx.tso_frames++;
    }

    if (s->tx.sum_needed & E1000_TXD_POPTS_TXSM)
        e1000_putsum(s->tx.data, s->tx.size, props->tucso, props->tucss, props->tucse);
    if (s->tx.sum_needed & E1000_TXD_POPTS_IXSM)
        e1000_putsum(s->tx.data, s->tx.size, props->ipcso, props->ipcss, props->ipcse);

    if (s->tx.vlan_needed) {
        memmove(s->tx.vlan, s->tx.data, 4);
        memmove(s->tx.data, s->tx.data + 4, 8);
        memcpy(s->tx.data + 8, s->tx.vlan_header, 4);
        e1000_send_packet(s, s->tx.vlan, s->tx.size + 4);
    } else {
        e1000_send_packet(s, s->tx.data, s->tx.size);
    }
}

static void
e1000_process_tx_desc(E1000State *s, struct e1000_tx_desc *dp)
{
    uint32_t txd_lower = le32toh(dp->lower.data);
    uint32_t dtype = txd_lower & (E1000_TXD_CMD_DEXT | E1000_TXD_DTYP_D);
    unsigned int split_size = txd_lower & 0xFFFF;
    unsigned int bytes, sz;
    unsigned int msh = 0xFFFFF;
    uint64_t addr;
    struct e1000_context_desc *xp = (struct e1000_context_desc *) dp;

    s->mit_ide |= (txd_lower & E1000_TXD_CMD_IDE);

    if (dtype == E1000_TXD_CMD_DEXT) {
        /* Context descriptor */
        if (le32toh(xp->cmd_and_length) & E1000_TXD_CMD_TSE) {
            e1000_read_tx_ctx_descr(xp, &s->tx.tso_props);
            s->tx.tso_frames = 0;
        } else {
            e1000_read_tx_ctx_descr(xp, &s->tx.props);
        }
        return;
    } else if (dtype == (E1000_TXD_CMD_DEXT | E1000_TXD_DTYP_D)) {
        /* Data descriptor */
        if (s->tx.size == 0)
            s->tx.sum_needed = le32toh(dp->upper.data) >> 8;
        s->tx.cptse = (txd_lower & E1000_TXD_CMD_TSE) ? true : false;
    } else {
        /* Legacy descriptor */
        s->tx.cptse = false;
    }

    /* VLAN handling */
    if ((s->mac_reg[CTRL] & E1000_CTRL_VME) &&
        (txd_lower & E1000_TXD_CMD_VLE) &&
        (s->tx.cptse || (txd_lower & E1000_TXD_CMD_EOP))) {
        s->tx.vlan_needed = 1;
        s->tx.vlan_header[0] = (uint8_t)(s->mac_reg[VET] >> 8);
        s->tx.vlan_header[1] = (uint8_t)(s->mac_reg[VET]);
        s->tx.vlan_header[2] = (uint8_t)(le16toh(dp->upper.fields.special) >> 8);
        s->tx.vlan_header[3] = (uint8_t)(le16toh(dp->upper.fields.special));
    }

    addr = le64toh(dp->buffer_addr);
    if (s->tx.cptse) {
        msh = s->tx.tso_props.hdr_len + s->tx.tso_props.mss;
        do {
            bytes = split_size;
            if (s->tx.size >= msh)
                goto eop;
            if (s->tx.size + bytes > msh)
                bytes = msh - s->tx.size;
            bytes = (bytes < (sizeof(s->tx.data) - s->tx.size)) ? bytes : (unsigned int)(sizeof(s->tx.data) - s->tx.size);
            dma_bm_read(addr, s->tx.data + s->tx.size, bytes, 1);
            sz = s->tx.size + bytes;
            if (sz >= s->tx.tso_props.hdr_len && s->tx.size < s->tx.tso_props.hdr_len)
                memcpy(s->tx.header, s->tx.data, s->tx.tso_props.hdr_len);
            s->tx.size = (uint16_t) sz;
            addr += bytes;
            if (sz == msh) {
                e1000_xmit_seg(s);
                memcpy(s->tx.data, s->tx.header, s->tx.tso_props.hdr_len);
                s->tx.size = s->tx.tso_props.hdr_len;
            }
            split_size -= bytes;
        } while (bytes && split_size);
    } else {
        split_size = (split_size < (unsigned int)(sizeof(s->tx.data) - s->tx.size)) ? split_size : (unsigned int)(sizeof(s->tx.data) - s->tx.size);
        dma_bm_read(addr, s->tx.data + s->tx.size, split_size, 1);
        s->tx.size += (uint16_t) split_size;
    }

eop:
    if (!(txd_lower & E1000_TXD_CMD_EOP))
        return;

    if (!(s->tx.cptse && s->tx.size < s->tx.tso_props.hdr_len))
        e1000_xmit_seg(s);

    s->tx.tso_frames = 0;
    s->tx.sum_needed = 0;
    s->tx.vlan_needed = 0;
    s->tx.size = 0;
    s->tx.cptse = false;
}

static uint32_t
e1000_txdesc_writeback(E1000State *s, uint32_t base, struct e1000_tx_desc *dp)
{
    uint32_t txd_lower = le32toh(dp->lower.data);
    uint32_t txd_upper;

    if (!(txd_lower & (E1000_TXD_CMD_RS | E1000_TXD_CMD_RPS)))
        return 0;

    txd_upper = (le32toh(dp->upper.data) | E1000_TXD_STAT_DD) &
                ~(E1000_TXD_STAT_EC | E1000_TXD_STAT_LC | E1000_TXD_STAT_TU);
    dp->upper.data = htole32(txd_upper);
    dma_bm_write(base + offsetof(struct e1000_tx_desc, upper),
                 (uint8_t *) &dp->upper, sizeof(dp->upper), 1);
    return E1000_ICR_TXDW;
}

static void
e1000_start_xmit(E1000State *s)
{
    uint32_t base;
    struct e1000_tx_desc desc;
    uint32_t tdh_start = s->mac_reg[TDH];
    uint32_t cause = E1000_ICR_TXQE;

    if (!(s->mac_reg[TCTL] & E1000_TCTL_EN))
        return;
    if (s->tx.busy)
        return;

    s->tx.busy = true;

    while (s->mac_reg[TDH] != s->mac_reg[TDT]) {
        uint64_t bah = s->mac_reg[TDBAH];
        uint64_t bal = s->mac_reg[TDBAL] & ~0xF;
        base = (uint32_t)((bah << 32) + bal +
               sizeof(struct e1000_tx_desc) * s->mac_reg[TDH]);

        dma_bm_read(base, (uint8_t *) &desc, sizeof(desc), 1);
        e1000_process_tx_desc(s, &desc);
        cause |= e1000_txdesc_writeback(s, base, &desc);

        if (++s->mac_reg[TDH] * sizeof(desc) >= s->mac_reg[TDLEN])
            s->mac_reg[TDH] = 0;

        if (s->mac_reg[TDH] == tdh_start ||
            tdh_start >= s->mac_reg[TDLEN] / sizeof(desc))
            break;
    }

    s->tx.busy = false;
    e1000_set_ics(s, cause);
}

/*
 * ========================================================================
 *  RX path
 * ========================================================================
 */
static bool
e1000_has_rxbufs(E1000State *s, uint32_t total_size)
{
    int bufs;
    if (total_size <= s->rxbuf_size)
        return s->mac_reg[RDH] != s->mac_reg[RDT];

    if (s->mac_reg[RDH] < s->mac_reg[RDT])
        bufs = s->mac_reg[RDT] - s->mac_reg[RDH];
    else if (s->mac_reg[RDH] > s->mac_reg[RDT])
        bufs = s->mac_reg[RDLEN] / sizeof(struct e1000_rx_desc) +
               s->mac_reg[RDT] - s->mac_reg[RDH];
    else
        return false;

    return total_size <= (uint32_t) bufs * s->rxbuf_size;
}

static int
e1000_do_receive(void *priv, uint8_t *buf, int size_)
{
    E1000State *s = (E1000State *) priv;
    struct e1000_rx_desc desc;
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

    /* RX must be enabled */
    if (!(s->mac_reg[RCTL] & E1000_RCTL_EN))
        return 0;
    if (!(s->mac_reg[STATUS] & E1000_STATUS_LU))
        return 0;

    /* Discard oversized packets */
    if (size > (s->mac_reg[RCTL] & E1000_RCTL_LPE ? 16384 : ETH_MAX_PKT))
        return (int) size;

    /* Receive filter */
    if (!e1000_rx_group_filter(s, buf))
        return (int) size;
    if (!e1000_rx_vlan_filter(s, buf))
        return (int) size;

    /* VLAN stripping */
    if ((s->mac_reg[CTRL] & E1000_CTRL_VME) &&
        s->mac_reg[VET] &&
        e1000_is_vlan_packet(buf, (uint16_t) s->mac_reg[VET])) {
        vlan_special = htole16((uint16_t)((buf[14] << 8) | buf[15]));
        vlan_status = E1000_RXD_STAT_VP;
        /* Strip the VLAN tag by adjusting pointers */
        memmove(buf + 4, buf, 12);
        buf += 4;
        size -= 4;
    }

    /* FCS */
    total_size = size;
    if (!(s->mac_reg[RCTL] & E1000_RCTL_SECRC))
        total_size += ETH_FCS_LEN;

    rdh_start = s->mac_reg[RDH];
    desc_offset = 0;

    if (!e1000_has_rxbufs(s, (uint32_t) total_size)) {
        e1000_inc_reg(s, RNBC);
        e1000_inc_reg(s, MPC);
        e1000_set_ics(s, E1000_ICR_RXO);
        return -1;
    }

    do {
        desc_size = total_size - desc_offset;
        if (desc_size > s->rxbuf_size)
            desc_size = s->rxbuf_size;

        uint64_t bah = s->mac_reg[RDBAH];
        uint64_t bal = s->mac_reg[RDBAL] & ~0xF;
        base = (uint32_t)((bah << 32) + bal +
               sizeof(struct e1000_rx_desc) * s->mac_reg[RDH]);

        dma_bm_read(base, (uint8_t *) &desc, sizeof(desc), 1);
        desc.special = vlan_special;
        desc.status &= ~E1000_RXD_STAT_DD;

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
            if (desc_offset >= total_size) {
                desc.status |= E1000_RXD_STAT_EOP | E1000_RXD_STAT_IXSM;
            } else {
                desc.status &= ~E1000_RXD_STAT_EOP;
            }
        }

        /* Write back whole descriptor first, then set DD */
        dma_bm_write(base, (uint8_t *) &desc, sizeof(desc), 1);
        desc.status |= (vlan_status | E1000_RXD_STAT_DD);
        dma_bm_write(base + offsetof(struct e1000_rx_desc, status),
                     &desc.status, sizeof(desc.status), 1);

        if (++s->mac_reg[RDH] * sizeof(desc) >= s->mac_reg[RDLEN])
            s->mac_reg[RDH] = 0;

        if (s->mac_reg[RDH] == rdh_start ||
            rdh_start >= s->mac_reg[RDLEN] / sizeof(desc)) {
            e1000_inc_reg(s, RNBC);
            e1000_set_ics(s, E1000_ICR_RXO);
            return -1;
        }
    } while (desc_offset < total_size);

    e1000_update_rx_stats(s, (int) size, (int) total_size);

    n = E1000_ICR_RXT0;
    rdt = s->mac_reg[RDT];
    if (rdt < s->mac_reg[RDH])
        rdt += s->mac_reg[RDLEN] / sizeof(struct e1000_rx_desc);
    if (((rdt - s->mac_reg[RDH]) * sizeof(struct e1000_rx_desc)) <=
        (s->mac_reg[RDLEN] >> s->rxbuf_min_shift))
        n |= E1000_ICR_RXDMT0;

    e1000_set_ics(s, n);
    return (int) size;
}

/*
 * ========================================================================
 *  Register read/write dispatch
 * ========================================================================
 */

/* Read-only register reader */
static uint32_t
mac_readreg(E1000State *s, int index)
{
    return s->mac_reg[index];
}

/* ICR read clears */
static uint32_t
mac_icr_read(E1000State *s, int index)
{
    uint32_t ret = s->mac_reg[ICR];
    e1000_set_interrupt_cause(s, 0);
    return ret;
}

/* Clear on read (32-bit counter) */
static uint32_t
mac_read_clr4(E1000State *s, int index)
{
    uint32_t ret = s->mac_reg[index];
    s->mac_reg[index] = 0;
    return ret;
}

/* Clear on read pair (64-bit counter) */
static uint32_t
mac_read_clr8(E1000State *s, int index)
{
    uint32_t ret = s->mac_reg[index];
    s->mac_reg[index] = 0;
    s->mac_reg[index - 1] = 0;
    return ret;
}

/* Write hooks */
static void
mac_writereg(E1000State *s, int index, uint32_t val)
{
    s->mac_reg[index] = val;
}

static void
set_rdt(E1000State *s, int index, uint32_t val)
{
    s->mac_reg[index] = val & 0xFFFF;
}

static void
set_16bit(E1000State *s, int index, uint32_t val)
{
    s->mac_reg[index] = val & 0xFFFF;
}

static void
set_11bit(E1000State *s, int index, uint32_t val)
{
    s->mac_reg[index] = val & ((1 << 11) - 1);
}

static void
set_13bit(E1000State *s, int index, uint32_t val)
{
    s->mac_reg[index] = val & ((1 << 13) - 1);
}

static void
set_4bit(E1000State *s, int index, uint32_t val)
{
    s->mac_reg[index] = val & 0xF;
}

static void
set_dlen(E1000State *s, int index, uint32_t val)
{
    s->mac_reg[index] = val & 0xFFF80;
}

static void
set_tctl(E1000State *s, int index, uint32_t val)
{
    s->mac_reg[index] = val;
    s->mac_reg[TDT] &= 0xFFFF;
    e1000_start_xmit(s);
}

static void
set_icr(E1000State *s, int index, uint32_t val)
{
    e1000_set_interrupt_cause(s, s->mac_reg[ICR] & ~val);
}

static void
set_imc(E1000State *s, int index, uint32_t val)
{
    s->mac_reg[IMS] &= ~val;
    e1000_set_ics(s, 0);
}

static void
set_ims(E1000State *s, int index, uint32_t val)
{
    s->mac_reg[IMS] |= val;
    e1000_set_ics(s, 0);
}

static void
set_ctrl(E1000State *s, int index, uint32_t val)
{
    s->mac_reg[CTRL] = val & ~E1000_CTRL_RST;
}

static void
set_rx_control(E1000State *s, int index, uint32_t val)
{
    s->mac_reg[RCTL] = val;
    s->rxbuf_size = e1000_rxbufsize(val);
    s->rxbuf_min_shift = ((val / E1000_RCTL_RDMTS_QUAT) & 3) + 1;
}

/*
 * ========================================================================
 *  MMIO / I/O port handlers
 * ========================================================================
 */

/* Lookup tables for register dispatch.
 * Index = register offset >> 2.
 * Using function pointers eliminates a huge switch block.
 * Only registers that need special handling get a non-NULL entry.
 */

typedef uint32_t (*e1000_reg_read_fn)(E1000State *, int);
typedef void     (*e1000_reg_write_fn)(E1000State *, int, uint32_t);

/* Read dispatch (only special readers listed; all others use mac_readreg) */
static uint32_t
e1000_mmio_read_reg(E1000State *s, uint32_t addr)
{
    unsigned int index = (addr & 0x1FFFF) >> 2;

    if (index >= E1000_MAC_REG_COUNT)
        return 0;

    switch (index) {
        case ICR:    return mac_icr_read(s, index);
        case EECD:   return e1000_get_eecd(s);
        case EERD:   return e1000_flash_eerd_read(s);

        /* 64-bit counters (clear on read of high dword) */
        case TORH:   case TOTH:   case GORCH: case GOTCH:
            return mac_read_clr8(s, index);

        /* 32-bit counters (clear on read) */
        case PRC64:  case PRC127: case PRC255: case PRC511:
        case PRC1023:case PRC1522:
        case PTC64:  case PTC127: case PTC255: case PTC511:
        case PTC1023:case PTC1522:
        case GPRC:   case GPTC:   case TPT:    case TPR:
        case RUC:    case ROC:    case BPRC:   case MPRC:
        case TSCTC:  case BPTC:   case MPTC:
            return mac_read_clr4(s, index);

        /* Statistics that need clearing (error counters) */
        case CRCERRS: case ALGNERRC: case SYMERRS: case RXERRC:
        case MPC:     case SCC:      case ECOL:    case MCC:
        case LATECOL: case COLC:     case DC:      case TNCRS:
        case SEQEC:   case CEXTERR:  case RLEC:
        case XONRXC:  case XONTXC:   case XOFFRXC: case XOFFTXC:
        case FCRUC:   case RNBC:     case RFC:      case RJC:
        case TSCTFC:
            return mac_read_clr4(s, index);

        default:
            return s->mac_reg[index];
    }
}

static void
e1000_mmio_write_reg(E1000State *s, uint32_t addr, uint32_t val)
{
    unsigned int index = (addr & 0x1FFFF) >> 2;

    if (index >= E1000_MAC_REG_COUNT)
        return;

    switch (index) {
        /* Special write handlers */
        case EECD:   e1000_set_eecd(s, val); break;
        case EERD:   s->mac_reg[EERD] = val; break;  /* read triggers in read handler */
        case MDIC:   e1000_set_mdic(s, val); break;
        case ICR:    set_icr(s, index, val); break;
        case ICS:    e1000_set_ics(s, val); break;
        case IMS:    set_ims(s, index, val); break;
        case IMC:    set_imc(s, index, val); break;
        case CTRL:   set_ctrl(s, index, val); break;
        case RCTL:   set_rx_control(s, index, val); break;
        case TCTL:   set_tctl(s, index, val); break;
        case TDT:    set_tctl(s, index, val); break;
        case TDH:    set_16bit(s, index, val); break;
        case RDH:    set_16bit(s, index, val); break;
        case RDT:    set_rdt(s, index, val); break;
        case RDTR:   set_16bit(s, index, val); break;
        case RADV:   set_16bit(s, index, val); break;
        case TADV:   set_16bit(s, index, val); break;
        case ITR:    set_16bit(s, index, val); break;
        case RDLEN:  set_dlen(s, index, val); break;
        case TDLEN:  set_dlen(s, index, val); break;

        /* FIFO debug regs - limited bits */
        case TDFH:   case TDFT:   set_11bit(s, index, val); break;
        case TDFHS:  case TDFTS:  case TDFPC: set_13bit(s, index, val); break;
        case RDFH:   case RDFT:   set_13bit(s, index, val); break;
        case RDFHS:  case RDFTS:  case RDFPC: set_13bit(s, index, val); break;
        case AIT:    set_16bit(s, index, val); break;

        /* General writable registers */
        case PBA:    case SWSM:   case WUFC:   case LEDCTL:
        case TDBAL:  case TDBAH:  case TXDCTL: case RDBAH:
        case RDBAL:  case VET:    case FCRUC:  case IPAV:
        case WUC:    case WUS:
            s->mac_reg[index] = val;
            break;

        /* Range registers */
        default:
            /* RA (Receive Address) */
            if (index >= RA && index < RA + 32) {
                s->mac_reg[index] = val;
                break;
            }
            /* MTA (Multicast Table) */
            if (index >= MTA && index < MTA + E1000_MC_TBL_SIZE) {
                s->mac_reg[index] = val;
                break;
            }
            /* VFTA (VLAN Filter) */
            if (index >= VFTA && index < VFTA + E1000_VLAN_FILTER_TBL_SIZE) {
                s->mac_reg[index] = val;
                break;
            }
            /* WUPM (Wakeup Packet Memory) */
            if (index >= WUPM && index < WUPM + 32) {
                s->mac_reg[index] = val;
                break;
            }
            /* Flexible filter tables */
            if (index >= FFLT && index < FFLT + 7) {
                set_11bit(s, index, val);
                break;
            }
            if ((index >= FFMT && index < FFMT + 255) ||
                (index >= FFVT && index < FFVT + 255)) {
                s->mac_reg[index] = val;
                break;
            }
            /* IP address tables */
            if ((index >= IP4AT && index < IP4AT + 7) ||
                (index >= IP6AT && index < IP6AT + 4)) {
                s->mac_reg[index] = val;
                break;
            }
            /* PBM (Packet Buffer Memory) */
            if (index >= PBM && index < PBM + 16384) {
                s->mac_reg[index] = val;
                break;
            }
            /* Unknown: silently ignore */
            e1000_log("E1000: MMIO write to unknown reg 0x%05X = 0x%08X\n",
                     index << 2, val);
            break;
    }
}

/*
 * MMIO handlers (mem_mapping_t callbacks)
 */
static uint8_t
e1000_mmio_readb(uint32_t addr, void *priv)
{
    E1000State *s = (E1000State *) priv;
    uint32_t aligned = addr & ~3;
    uint32_t val = e1000_mmio_read_reg(s, aligned - s->mem_base);
    return (uint8_t)(val >> (8 * (addr & 3)));
}

static uint16_t
e1000_mmio_readw(uint32_t addr, void *priv)
{
    E1000State *s = (E1000State *) priv;
    uint32_t aligned = addr & ~3;
    uint32_t val = e1000_mmio_read_reg(s, aligned - s->mem_base);
    return (uint16_t)(val >> (8 * (addr & 3)));
}

static uint32_t
e1000_mmio_readl(uint32_t addr, void *priv)
{
    E1000State *s = (E1000State *) priv;
    return e1000_mmio_read_reg(s, addr - s->mem_base);
}

static void
e1000_mmio_writeb(uint32_t addr, uint8_t val, void *priv)
{
    E1000State *s = (E1000State *) priv;
    uint32_t aligned = addr & ~3;
    uint32_t cur = e1000_mmio_read_reg(s, aligned - s->mem_base);
    int shift = 8 * (addr & 3);
    cur = (cur & ~(0xFF << shift)) | ((uint32_t) val << shift);
    e1000_mmio_write_reg(s, aligned - s->mem_base, cur);
}

static void
e1000_mmio_writew(uint32_t addr, uint16_t val, void *priv)
{
    E1000State *s = (E1000State *) priv;
    uint32_t aligned = addr & ~3;
    uint32_t cur = e1000_mmio_read_reg(s, aligned - s->mem_base);
    int shift = 8 * (addr & 3);
    cur = (cur & ~(0xFFFF << shift)) | ((uint32_t) val << shift);
    e1000_mmio_write_reg(s, aligned - s->mem_base, cur);
}

static void
e1000_mmio_writel(uint32_t addr, uint32_t val, void *priv)
{
    E1000State *s = (E1000State *) priv;
    e1000_mmio_write_reg(s, addr - s->mem_base, val);
}

/*
 * I/O port handlers (BAR1 - 64 byte, but mostly unused in practice)
 * E1000 I/O port space is indirect: write address to IOADDR, read/write data at IODATA.
 */
#define E1000_IOADDR 0x00
#define E1000_IODATA 0x04

static uint8_t  e1000_io_readb(uint16_t port, void *priv) { (void) port; (void) priv; return 0xFF; }
static uint16_t e1000_io_readw(uint16_t port, void *priv) { (void) port; (void) priv; return 0xFFFF; }

static uint32_t
e1000_io_readl(uint16_t port, void *priv)
{
    E1000State *s = (E1000State *) priv;
    uint16_t off = port - s->io_base;

    if (off == E1000_IODATA)
        return e1000_mmio_read_reg(s, s->mac_reg[0x80000 - 1]); /* stored ioaddr */
    return 0;
}

static void e1000_io_writeb(uint16_t port, uint8_t val, void *priv) { (void) port; (void) val; (void) priv; }
static void e1000_io_writew(uint16_t port, uint16_t val, void *priv) { (void) port; (void) val; (void) priv; }

static void
e1000_io_writel(uint16_t port, uint32_t val, void *priv)
{
    E1000State *s = (E1000State *) priv;
    uint16_t off = port - s->io_base;

    if (off == E1000_IOADDR) {
        /* Store I/O address for indirect access (use a scratch location) */
        if (E1000_MAC_REG_COUNT > 0x7FFFF)
            return;
        /* We borrow an unused high register index to store the ioaddr.
         * The actual register file is only 0x8000 dwords. */
        s->mac_reg[0x8000 - 1] = val;
    } else if (off == E1000_IODATA) {
        e1000_mmio_write_reg(s, s->mac_reg[0x8000 - 1], val);
    }
}

/*
 * ========================================================================
 *  PCI config space
 * ========================================================================
 */
static uint8_t
e1000_pci_read(UNUSED(int func), int addr, UNUSED(int len), void *priv)
{
    E1000State *s = (E1000State *) priv;
    const E1000Variant *v = e1000_get_variant(s);

    switch (addr) {
        case 0x00: return E1000_VENDOR_ID & 0xFF;
        case 0x01: return (E1000_VENDOR_ID >> 8) & 0xFF;
        case 0x02: return v->device_id & 0xFF;
        case 0x03: return (v->device_id >> 8) & 0xFF;
        case 0x06: return 0x10;  /* Status: capabilities list */
        case 0x07: return 0x02;
        case 0x08: return v->revision;
        case 0x09: return 0x00;  /* Prog IF */
        case 0x0A: return 0x00;  /* Ethernet subclass */
        case 0x0B: return 0x02;  /* Network class */
        case 0x0D: return s->pci_conf[0x0D]; /* Latency */
        case 0x10: return 0x00;  /* BAR0: Memory */
        case 0x14: return 0x01;  /* BAR1: I/O */
        case 0x2C: return E1000_VENDOR_ID & 0xFF;
        case 0x2D: return (E1000_VENDOR_ID >> 8) & 0xFF;
        case 0x2E: return v->device_id & 0xFF;
        case 0x2F: return (v->device_id >> 8) & 0xFF;
        case 0x3D: return PCI_INTA;
        case 0x3E: return 0xFF;  /* MIN_GNT */
        case 0x3F: return 0x00;  /* MAX_LAT */
        default:
            return s->pci_conf[addr & 0xFF];
    }
}

static void
e1000_pci_write(UNUSED(int func), int addr, UNUSED(int len), uint8_t val, void *priv)
{
    E1000State *s = (E1000State *) priv;

    switch (addr) {
        case 0x04: /* Command */
            /* Remove old I/O handlers */
            io_removehandler(s->io_base, E1000_IOPORT_SIZE,
                             e1000_io_readb, e1000_io_readw, e1000_io_readl,
                             e1000_io_writeb, e1000_io_writew, e1000_io_writel, priv);
            mem_mapping_disable(&s->bar_mem);

            s->pci_conf[0x04] = val;

            if (val & PCI_COMMAND_IO)
                io_sethandler(s->io_base, E1000_IOPORT_SIZE,
                              e1000_io_readb, e1000_io_readw, e1000_io_readl,
                              e1000_io_writeb, e1000_io_writew, e1000_io_writel, priv);
            if ((val & PCI_COMMAND_MEM) && s->mem_base)
                mem_mapping_enable(&s->bar_mem);
            break;

        case 0x05:
            s->pci_conf[0x05] = val & 0x01;
            break;

        case 0x0C: /* Cache line */
            s->pci_conf[0x0C] = val;
            break;

        case 0x0D: /* Latency */
            s->pci_conf[0x0D] = val;
            break;

        /* BAR0 (MMIO - 128 KiB) */
        case 0x10: case 0x11: case 0x12: case 0x13:
            s->pci_conf[addr] = val;
            s->mem_base = (s->pci_conf[0x10] & 0xF0) |
                          ((uint32_t) s->pci_conf[0x11] << 8) |
                          ((uint32_t) s->pci_conf[0x12] << 16) |
                          ((uint32_t) s->pci_conf[0x13] << 24);
            s->mem_base &= 0xFFFE0000;  /* 128 KiB aligned */
            if ((s->pci_conf[0x04] & PCI_COMMAND_MEM) && s->mem_base)
                mem_mapping_set_addr(&s->bar_mem, s->mem_base, E1000_MMIO_SIZE);
            break;

        /* BAR1 (I/O - 64 bytes) */
        case 0x14: case 0x15:
            io_removehandler(s->io_base, E1000_IOPORT_SIZE,
                             e1000_io_readb, e1000_io_readw, e1000_io_readl,
                             e1000_io_writeb, e1000_io_writew, e1000_io_writel, priv);
            s->pci_conf[addr] = val;
            s->io_base = (s->pci_conf[0x14] & 0xC0) |
                         ((uint16_t) s->pci_conf[0x15] << 8);
            if (s->pci_conf[0x04] & PCI_COMMAND_IO)
                io_sethandler(s->io_base, E1000_IOPORT_SIZE,
                              e1000_io_readb, e1000_io_readw, e1000_io_readl,
                              e1000_io_writeb, e1000_io_writew, e1000_io_writel, priv);
            break;

        case 0x3C: /* IRQ line */
            s->pci_conf[0x3C] = val;
            break;

        default:
            break;
    }
}

/*
 * ========================================================================
 *  Device reset
 * ========================================================================
 */
static void
e1000_reset(void *priv)
{
    E1000State *s = (E1000State *) priv;
    const E1000Variant *v = e1000_get_variant(s);

    /* Reset timers */
    timer_disable(&s->mit_timer);
    timer_disable(&s->autoneg_timer);
    s->mit_timer_on = false;
    s->mit_irq_level = false;
    s->mit_ide = 0;

    /* Reset PHY */
    memset(s->phy_reg, 0, sizeof(s->phy_reg));
    memcpy(s->phy_reg, phy_reg_init, sizeof(phy_reg_init));
    s->phy_reg[MII_PHYID2] = v->phy_id2;

    /* Reset MAC registers */
    memset(s->mac_reg, 0, sizeof(s->mac_reg));
    memcpy(s->mac_reg, mac_reg_init, sizeof(mac_reg_init));
    s->mac_reg[VET] = ETH_P_VLAN;

    /* Reset RX buf */
    s->rxbuf_size = 2048;
    s->rxbuf_min_shift = 1;

    /* Reset TX state */
    memset(&s->tx, 0, sizeof(s->tx));

    /* Reset EEPROM bitbang state */
    memset(&s->eecd_state, 0, sizeof(s->eecd_state));

    /* Copy MAC address into RA[0] */
    s->mac_reg[RA] = s->mac_addr[0] |
                     ((uint32_t) s->mac_addr[1] << 8) |
                     ((uint32_t) s->mac_addr[2] << 16) |
                     ((uint32_t) s->mac_addr[3] << 24);
    s->mac_reg[RA + 1] = s->mac_addr[4] |
                         ((uint32_t) s->mac_addr[5] << 8) |
                         E1000_RAH_AV;
}

/*
 * ========================================================================
 *  PCI / device timer
 * ========================================================================
 */
static void
e1000_pci_timer_cb(void *priv)
{
    E1000State *s = (E1000State *) priv;
    timer_on_auto(&s->pci_timer, 1000000.0 / (double) cpu_pci_speed);
}

/*
 * ========================================================================
 *  Device init / close
 * ========================================================================
 */
static void *
e1000_init(const device_t *info)
{
    E1000State *s = calloc(1, sizeof(E1000State));
    uint32_t    mac;
    uint8_t     mac_bytes[6];

    s->variant = info->local;
    s->inst = device_get_instance();

    /* PCI card setup */
    mem_mapping_add(&s->bar_mem, 0, 0,
                    e1000_mmio_readb, e1000_mmio_readw, e1000_mmio_readl,
                    e1000_mmio_writeb, e1000_mmio_writew, e1000_mmio_writel,
                    NULL, MEM_MAPPING_EXTERNAL, s);
    pci_add_card(PCI_ADD_NORMAL, e1000_pci_read, e1000_pci_write, s, &s->pci_slot);

    /* Set initial PCI config values */
    s->pci_conf[0x0D] = 0x40; /* Latency timer */

    /* MAC address setup - Intel OUI 00:08:C7 */
    mac_bytes[0] = 0x00;
    mac_bytes[1] = 0x08;
    mac_bytes[2] = 0xC7;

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

    /* Initialize EEPROM */
    e1000_eeprom_init(s);

    /* Register network card */
    s->nic = network_attach(s, s->mac_addr, e1000_do_receive, e1000_set_link_status);

    /* Timers */
    timer_add(&s->mit_timer, e1000_mit_timer_cb, s, 0);
    timer_add(&s->autoneg_timer, e1000_autoneg_timer_cb, s, 0);
    timer_add(&s->pci_timer, e1000_pci_timer_cb, s, 0);
    timer_on_auto(&s->pci_timer, 1000000.0 / (double) cpu_pci_speed);

    return s;
}

static void
e1000_close(void *priv)
{
    free(priv);
}

/*
 * ========================================================================
 *  Device config and registration
 * ========================================================================
 */
// clang-format off
static const device_config_t e1000_config[] = {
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

const device_t intel_e1000_device = {
    .name          = "Intel PRO/1000 MT Desktop (82540EM)",
    .internal_name = "e1000",
    .flags         = DEVICE_PCI,
    .local         = 0,
    .init          = e1000_init,
    .close         = e1000_close,
    .reset         = e1000_reset,
    .available     = NULL,
    .speed_changed = NULL,
    .force_redraw  = NULL,
    .config        = e1000_config
};

const device_t intel_e1000_82544gc_device = {
    .name          = "Intel PRO/1000 T Server (82544GC)",
    .internal_name = "e1000_82544gc",
    .flags         = DEVICE_PCI,
    .local         = 1,
    .init          = e1000_init,
    .close         = e1000_close,
    .reset         = e1000_reset,
    .available     = NULL,
    .speed_changed = NULL,
    .force_redraw  = NULL,
    .config        = e1000_config
};

const device_t intel_e1000_82545em_device = {
    .name          = "Intel PRO/1000 MT Server (82545EM)",
    .internal_name = "e1000_82545em",
    .flags         = DEVICE_PCI,
    .local         = 2,
    .init          = e1000_init,
    .close         = e1000_close,
    .reset         = e1000_reset,
    .available     = NULL,
    .speed_changed = NULL,
    .force_redraw  = NULL,
    .config        = e1000_config
};

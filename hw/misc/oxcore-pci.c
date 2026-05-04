#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/error-report.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/sockets.h"
#include "qemu/cutils.h"
#include "qemu/units.h"
#include "hw/core/qdev-properties.h"
#include "hw/pci/pci_device.h"
#include "system/memory.h"
#include "qom/object.h"

#define TYPE_OXCORE_PCI "oxcore-pci"
OBJECT_DECLARE_SIMPLE_TYPE(OxcorePciState, OXCORE_PCI)

#define OXCORE_PCI_DEFAULT_SOCKET_PATH "/tmp/oxcore-pci-backend.sock"
#define OXCORE_PCI_DEVICE_ID 0x11f0

#define OXCORE_PCI_BAR0_SIZE 0x20000
#define OXCORE_PCI_PERI_BASE 0x00000
#define OXCORE_PCI_PERI_SIZE 0x01000
#define OXCORE_PCI_TEN_BASE  0x08000
#define OXCORE_PCI_SIMT_BASE 0x10000
#define OXCORE_PCI_ENGINE_SIZE 0x08000

#define OXCORE_PCI_IPC_MAGIC 0x4f585043u
#define OXCORE_PCI_IPC_VERSION 1u
#define OXCORE_PCI_DEFAULT_HOSTMEM_PHYS_BASE 0x400000000ULL
#define OXCORE_PCI_DEFAULT_HOSTMEM_SIZE (16ULL * GiB)

typedef enum OxcorePciIpcOp {
    OXCORE_PCI_IPC_OP_HELLO = 1,
    OXCORE_PCI_IPC_OP_ATTACH_MEM = 2,
    OXCORE_PCI_IPC_OP_BAR0_READ = 3,
    OXCORE_PCI_IPC_OP_BAR0_WRITE = 4,
    OXCORE_PCI_IPC_OP_KICK = 5,
    OXCORE_PCI_IPC_OP_RESET = 6,
    OXCORE_PCI_IPC_OP_SHUTDOWN = 7,
} OxcorePciIpcOp;

typedef enum OxcorePciIpcBank {
    OXCORE_PCI_IPC_BANK_PERI = 0,
    OXCORE_PCI_IPC_BANK_TEN = 1,
    OXCORE_PCI_IPC_BANK_SIMT = 2,
} OxcorePciIpcBank;

typedef enum OxcorePciIpcStatus {
    OXCORE_PCI_IPC_STATUS_OK = 0,
    OXCORE_PCI_IPC_STATUS_BAD_REQUEST = -1,
    OXCORE_PCI_IPC_STATUS_UNSUPPORTED = -2,
    OXCORE_PCI_IPC_STATUS_BUSY = -3,
    OXCORE_PCI_IPC_STATUS_TIMEOUT = -4,
    OXCORE_PCI_IPC_STATUS_BACKEND_ERROR = -5,
} OxcorePciIpcStatus;

#define OXCORE_PCI_IPC_CAP_BAR0 (1ULL << 0)
#define OXCORE_PCI_IPC_CAP_BACKEND_FPGA (1ULL << 9)

typedef struct OxcorePciIpcReq {
    uint32_t magic;
    uint16_t version;
    uint16_t op;
    uint32_t seq;
    uint16_t bank;
    uint16_t size;
    uint64_t bank_offset;
    uint64_t data;
    uint8_t wstrb;
    uint8_t reserved[7];
    uint64_t aux;
} OxcorePciIpcReq;

typedef struct OxcorePciIpcRsp {
    uint32_t magic;
    uint16_t version;
    uint16_t op;
    uint32_t seq;
    int32_t status;
    uint64_t data;
    uint64_t aux;
} OxcorePciIpcRsp;

QEMU_BUILD_BUG_ON(sizeof(OxcorePciIpcReq) != 48);
QEMU_BUILD_BUG_ON(sizeof(OxcorePciIpcRsp) != 32);

struct OxcorePciState {
    PCIDevice parent_obj;

    MemoryRegion bar0;
    MemoryRegion bar4;

    char *socket_path;
    uint32_t timeout_ms;
    uint32_t seq;
    uint64_t caps;
    uint64_t hostmem_phys_base;
    uint64_t hostmem_size;
    void *hostmem_map_base;
    size_t hostmem_map_size;
    uint8_t *hostmem_ptr;
    int hostmem_fd;
    int ipc_fd;
};

static const char *oxcore_pci_op_name(uint16_t op)
{
    switch (op) {
    case OXCORE_PCI_IPC_OP_HELLO:
        return "HELLO";
    case OXCORE_PCI_IPC_OP_ATTACH_MEM:
        return "ATTACH_MEM";
    case OXCORE_PCI_IPC_OP_BAR0_READ:
        return "BAR0_READ";
    case OXCORE_PCI_IPC_OP_BAR0_WRITE:
        return "BAR0_WRITE";
    case OXCORE_PCI_IPC_OP_KICK:
        return "KICK";
    case OXCORE_PCI_IPC_OP_RESET:
        return "RESET";
    case OXCORE_PCI_IPC_OP_SHUTDOWN:
        return "SHUTDOWN";
    default:
        return "UNKNOWN";
    }
}

static bool oxcore_pci_set_socket_timeout(OxcorePciState *s, Error **errp)
{
    struct timeval tv = {
        .tv_sec = s->timeout_ms / 1000,
        .tv_usec = (s->timeout_ms % 1000) * 1000,
    };

    if (setsockopt(s->ipc_fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv)) < 0) {
        error_setg_errno(errp, errno, "failed to set IPC receive timeout");
        return false;
    }
    if (setsockopt(s->ipc_fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv)) < 0) {
        error_setg_errno(errp, errno, "failed to set IPC send timeout");
        return false;
    }
    return true;
}

static bool oxcore_pci_connect(OxcorePciState *s, Error **errp)
{
    struct sockaddr_un addr = {};
    const char *path = s->socket_path ?: OXCORE_PCI_DEFAULT_SOCKET_PATH;
    int fd;

    if (path[0] == '\0') {
        error_setg(errp, "socket-path must not be empty");
        return false;
    }
    if (strlen(path) >= sizeof(addr.sun_path)) {
        error_setg(errp, "socket-path is too long: %s", path);
        return false;
    }
    if (s->timeout_ms == 0) {
        error_setg(errp, "timeout-ms must be non-zero");
        return false;
    }

    fd = qemu_socket(AF_UNIX, SOCK_SEQPACKET, 0);
    if (fd < 0) {
        error_setg_errno(errp, errno, "failed to create OxCore IPC socket");
        return false;
    }

    addr.sun_family = AF_UNIX;
    pstrcpy(addr.sun_path, sizeof(addr.sun_path), path);
    if (connect(fd, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
        error_setg_errno(errp, errno, "failed to connect OxCore IPC socket %s",
                         path);
        qemu_close(fd);
        return false;
    }

    s->ipc_fd = fd;
    if (!oxcore_pci_set_socket_timeout(s, errp)) {
        qemu_close(fd);
        s->ipc_fd = -1;
        return false;
    }
    return true;
}

static bool oxcore_pci_ipc_xfer(OxcorePciState *s, OxcorePciIpcReq *req,
                                int send_fd, OxcorePciIpcRsp *rsp,
                                Error **errp)
{
    struct iovec iov = {
        .iov_base = req,
        .iov_len = sizeof(*req),
    };
    char control[CMSG_SPACE(sizeof(int))] = {};
    struct msghdr msg = {
        .msg_iov = &iov,
        .msg_iovlen = 1,
    };
    ssize_t ret;

    req->magic = OXCORE_PCI_IPC_MAGIC;
    req->version = OXCORE_PCI_IPC_VERSION;
    req->seq = ++s->seq;

    if (send_fd >= 0) {
        struct cmsghdr *cmsg;

        msg.msg_control = control;
        msg.msg_controllen = sizeof(control);
        cmsg = CMSG_FIRSTHDR(&msg);
        cmsg->cmsg_level = SOL_SOCKET;
        cmsg->cmsg_type = SCM_RIGHTS;
        cmsg->cmsg_len = CMSG_LEN(sizeof(int));
        memcpy(CMSG_DATA(cmsg), &send_fd, sizeof(send_fd));
        msg.msg_controllen = CMSG_SPACE(sizeof(int));
    }

    ret = RETRY_ON_EINTR(sendmsg(s->ipc_fd, &msg, MSG_NOSIGNAL));
    if (ret < 0) {
        error_setg_errno(errp, errno, "failed to send OxCore IPC %s",
                         oxcore_pci_op_name(req->op));
        return false;
    }
    if (ret != sizeof(*req)) {
        error_setg(errp, "short OxCore IPC %s send: got %zd expected %zu",
                   oxcore_pci_op_name(req->op), ret, sizeof(*req));
        return false;
    }

    ret = RETRY_ON_EINTR(recv(s->ipc_fd, rsp, sizeof(*rsp), 0));
    if (ret < 0) {
        error_setg_errno(errp, errno, "failed to receive OxCore IPC %s response",
                         oxcore_pci_op_name(req->op));
        return false;
    }
    if (ret == 0) {
        error_setg(errp, "OxCore IPC backend closed during %s",
                   oxcore_pci_op_name(req->op));
        return false;
    }
    if (ret != sizeof(*rsp)) {
        error_setg(errp, "short OxCore IPC %s response: got %zd expected %zu",
                   oxcore_pci_op_name(req->op), ret, sizeof(*rsp));
        return false;
    }
    if (rsp->magic != OXCORE_PCI_IPC_MAGIC ||
        rsp->version != OXCORE_PCI_IPC_VERSION ||
        rsp->op != req->op ||
        rsp->seq != req->seq) {
        error_setg(errp,
                   "bad OxCore IPC %s response header: magic=0x%08x "
                   "version=%u op=%u seq=%u",
                   oxcore_pci_op_name(req->op), rsp->magic, rsp->version,
                   rsp->op, rsp->seq);
        return false;
    }
    return true;
}

static bool oxcore_pci_ipc_xfer_ok(OxcorePciState *s, OxcorePciIpcReq *req,
                                   int send_fd, OxcorePciIpcRsp *rsp,
                                   Error **errp)
{
    if (!oxcore_pci_ipc_xfer(s, req, send_fd, rsp, errp)) {
        return false;
    }
    if (rsp->status != OXCORE_PCI_IPC_STATUS_OK) {
        error_setg(errp, "OxCore IPC %s failed: status=%d",
                   oxcore_pci_op_name(req->op), rsp->status);
        return false;
    }
    return true;
}

static bool oxcore_pci_decode_bar0(hwaddr addr, uint16_t *bank,
                                   uint64_t *bank_offset)
{
    if (addr < OXCORE_PCI_PERI_BASE + OXCORE_PCI_PERI_SIZE) {
        *bank = OXCORE_PCI_IPC_BANK_PERI;
        *bank_offset = addr - OXCORE_PCI_PERI_BASE;
        return true;
    }
    if (addr >= OXCORE_PCI_TEN_BASE &&
        addr < OXCORE_PCI_TEN_BASE + OXCORE_PCI_ENGINE_SIZE) {
        *bank = OXCORE_PCI_IPC_BANK_TEN;
        *bank_offset = addr - OXCORE_PCI_TEN_BASE;
        return true;
    }
    if (addr >= OXCORE_PCI_SIMT_BASE &&
        addr < OXCORE_PCI_SIMT_BASE + OXCORE_PCI_ENGINE_SIZE) {
        *bank = OXCORE_PCI_IPC_BANK_SIMT;
        *bank_offset = addr - OXCORE_PCI_SIMT_BASE;
        return true;
    }
    return false;
}

static void oxcore_pci_log_error(const char *context, Error *err)
{
    qemu_log_mask(LOG_GUEST_ERROR, "oxcore-pci: %s: %s\n", context,
                  error_get_pretty(err));
    error_free(err);
}

static uint64_t oxcore_pci_bar0_read(void *opaque, hwaddr addr, unsigned size)
{
    OxcorePciState *s = opaque;
    OxcorePciIpcReq req = {
        .op = OXCORE_PCI_IPC_OP_BAR0_READ,
        .size = size,
    };
    OxcorePciIpcRsp rsp = {};
    Error *err = NULL;

    if (size != sizeof(uint64_t) ||
        !oxcore_pci_decode_bar0(addr, &req.bank, &req.bank_offset)) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "oxcore-pci: invalid BAR0 read addr=0x%" HWADDR_PRIx
                      " size=%u\n",
                      addr, size);
        return UINT64_MAX;
    }

    if (!oxcore_pci_ipc_xfer_ok(s, &req, -1, &rsp, &err)) {
        oxcore_pci_log_error("BAR0 read failed", err);
        return UINT64_MAX;
    }
    return rsp.data;
}

static void oxcore_pci_bar0_write(void *opaque, hwaddr addr, uint64_t val,
                                  unsigned size)
{
    OxcorePciState *s = opaque;
    OxcorePciIpcReq req = {
        .op = OXCORE_PCI_IPC_OP_BAR0_WRITE,
        .size = size,
        .data = val,
        .wstrb = 0xff,
    };
    OxcorePciIpcRsp rsp = {};
    Error *err = NULL;

    if (size != sizeof(uint64_t) ||
        !oxcore_pci_decode_bar0(addr, &req.bank, &req.bank_offset)) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "oxcore-pci: invalid BAR0 write addr=0x%" HWADDR_PRIx
                      " size=%u val=0x%016" PRIx64 "\n",
                      addr, size, val);
        return;
    }

    if (!oxcore_pci_ipc_xfer_ok(s, &req, -1, &rsp, &err)) {
        oxcore_pci_log_error("BAR0 write failed", err);
    }
}

static const MemoryRegionOps oxcore_pci_bar0_ops = {
    .read = oxcore_pci_bar0_read,
    .write = oxcore_pci_bar0_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 8,
        .max_access_size = 8,
    },
    .impl = {
        .min_access_size = 8,
        .max_access_size = 8,
    },
};

static bool oxcore_pci_hello(OxcorePciState *s, Error **errp)
{
    OxcorePciIpcReq req = {
        .op = OXCORE_PCI_IPC_OP_HELLO,
    };
    OxcorePciIpcRsp rsp = {};

    if (!oxcore_pci_ipc_xfer_ok(s, &req, -1, &rsp, errp)) {
        return false;
    }
    if (rsp.aux != OXCORE_PCI_IPC_VERSION) {
        error_setg(errp, "unsupported OxCore IPC backend version: %" PRIu64,
                   rsp.aux);
        return false;
    }
    if (!(rsp.data & OXCORE_PCI_IPC_CAP_BAR0)) {
        error_setg(errp, "OxCore IPC backend does not support BAR0");
        return false;
    }
    if (!(rsp.data & OXCORE_PCI_IPC_CAP_BACKEND_FPGA)) {
        error_setg(errp, "OxCore PCI requires the FPGA backend");
        return false;
    }
    s->caps = rsp.data;
    return true;
}

static void oxcore_pci_close_hostmem(OxcorePciState *s)
{
    if (s->hostmem_map_base) {
        munmap(s->hostmem_map_base, s->hostmem_map_size);
        s->hostmem_map_base = NULL;
    }
    s->hostmem_map_size = 0;
    s->hostmem_ptr = NULL;
    if (s->hostmem_fd >= 0) {
        qemu_close(s->hostmem_fd);
        s->hostmem_fd = -1;
    }
}

static bool oxcore_pci_open_hostmem(OxcorePciState *s, Error **errp)
{
    long page_size;
    uint64_t page_mask;
    uint64_t map_phys_base;
    uint64_t page_offset;
    size_t map_size;
    int fd;
    void *map;

    if (s->hostmem_size == 0) {
        error_setg(errp, "hostmem-size must be non-zero");
        return false;
    }
    if (s->hostmem_size > SIZE_MAX) {
        error_setg(errp, "hostmem-size 0x%" PRIx64 " exceeds size_t",
                   s->hostmem_size);
        return false;
    }

    page_size = sysconf(_SC_PAGESIZE);
    if (page_size <= 0 || (page_size & (page_size - 1)) != 0) {
        error_setg(errp, "invalid host page size: %ld", page_size);
        return false;
    }

    page_mask = (uint64_t)page_size - 1;
    map_phys_base = s->hostmem_phys_base & ~page_mask;
    page_offset = s->hostmem_phys_base - map_phys_base;
    if (s->hostmem_size > SIZE_MAX - page_offset) {
        error_setg(errp,
                   "hostmem mmap size overflow: base=0x%" PRIx64
                   " size=0x%" PRIx64,
                   s->hostmem_phys_base, s->hostmem_size);
        return false;
    }
    map_size = (size_t)(s->hostmem_size + page_offset);

    fd = open("/dev/mem", O_RDWR | O_SYNC);
    if (fd < 0) {
        error_setg_errno(errp, errno, "failed to open /dev/mem");
        return false;
    }

    map = mmap(NULL, map_size, PROT_READ | PROT_WRITE, MAP_SHARED, fd,
               (off_t)map_phys_base);
    if (map == MAP_FAILED) {
        error_setg_errno(errp, errno,
                         "failed to mmap /dev/mem at phys=0x%" PRIx64
                         " size=0x%zx",
                         map_phys_base, map_size);
        qemu_close(fd);
        return false;
    }

    s->hostmem_fd = fd;
    s->hostmem_map_base = map;
    s->hostmem_map_size = map_size;
    s->hostmem_ptr = (uint8_t *)map + page_offset;
    memory_region_init_ram_device_ptr(&s->bar4, OBJECT(s),
                                      "oxcore-pci-bar4-hostmem",
                                      s->hostmem_size, s->hostmem_ptr);
    return true;
}

static void oxcore_pci_realize(PCIDevice *pdev, Error **errp)
{
    OxcorePciState *s = OXCORE_PCI(pdev);
    uint8_t *pci_conf = pdev->config;

    s->ipc_fd = -1;
    if (!oxcore_pci_connect(s, errp)) {
        return;
    }
    if (!oxcore_pci_hello(s, errp)) {
        qemu_close(s->ipc_fd);
        s->ipc_fd = -1;
        return;
    }

    pci_conf[PCI_COMMAND] = PCI_COMMAND_MEMORY;
    pci_config_set_interrupt_pin(pci_conf, 0);

    memory_region_init_io(&s->bar0, OBJECT(s), &oxcore_pci_bar0_ops, s,
                          "oxcore-pci-bar0", OXCORE_PCI_BAR0_SIZE);
    pci_register_bar(pdev, 0, PCI_BASE_ADDRESS_SPACE_MEMORY, &s->bar0);

    if (!oxcore_pci_open_hostmem(s, errp)) {
        qemu_close(s->ipc_fd);
        s->ipc_fd = -1;
        return;
    }
    pci_register_bar(pdev, 4,
                     PCI_BASE_ADDRESS_SPACE_MEMORY |
                     PCI_BASE_ADDRESS_MEM_PREFETCH |
                     PCI_BASE_ADDRESS_MEM_TYPE_64,
                     &s->bar4);
}

static void oxcore_pci_exit(PCIDevice *pdev)
{
    OxcorePciState *s = OXCORE_PCI(pdev);

    if (s->ipc_fd >= 0) {
        OxcorePciIpcReq req = {
            .op = OXCORE_PCI_IPC_OP_SHUTDOWN,
        };
        OxcorePciIpcRsp rsp = {};
        Error *err = NULL;

        if (!oxcore_pci_ipc_xfer(s, &req, -1, &rsp, &err)) {
            warn_reportf_err(err, "oxcore-pci shutdown failed: ");
        }
        qemu_close(s->ipc_fd);
        s->ipc_fd = -1;
    }
    oxcore_pci_close_hostmem(s);
}

static void oxcore_pci_reset(DeviceState *dev)
{
    OxcorePciState *s = OXCORE_PCI(dev);
    OxcorePciIpcReq req = {
        .op = OXCORE_PCI_IPC_OP_RESET,
    };
    OxcorePciIpcRsp rsp = {};
    Error *err = NULL;

    if (s->ipc_fd < 0) {
        return;
    }
    if (!oxcore_pci_ipc_xfer_ok(s, &req, -1, &rsp, &err)) {
        warn_reportf_err(err, "oxcore-pci reset failed: ");
    }
}

static void oxcore_pci_instance_init(Object *obj)
{
    OxcorePciState *s = OXCORE_PCI(obj);

    s->ipc_fd = -1;
    s->hostmem_fd = -1;
}

static const Property oxcore_pci_properties[] = {
    DEFINE_PROP_STRING("socket-path", OxcorePciState, socket_path),
    DEFINE_PROP_UINT32("timeout-ms", OxcorePciState, timeout_ms, 5000),
    DEFINE_PROP_UINT64("hostmem-phys-base", OxcorePciState,
                       hostmem_phys_base,
                       OXCORE_PCI_DEFAULT_HOSTMEM_PHYS_BASE),
    DEFINE_PROP_SIZE("hostmem-size", OxcorePciState, hostmem_size,
                     OXCORE_PCI_DEFAULT_HOSTMEM_SIZE),
};

static void oxcore_pci_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    PCIDeviceClass *k = PCI_DEVICE_CLASS(klass);

    k->realize = oxcore_pci_realize;
    k->exit = oxcore_pci_exit;
    k->vendor_id = PCI_VENDOR_ID_QEMU;
    k->device_id = OXCORE_PCI_DEVICE_ID;
    k->revision = 0x01;
    k->class_id = PCI_CLASS_OTHERS;
    dc->desc = "OxCore PCI IPC device";
    device_class_set_props(dc, oxcore_pci_properties);
    device_class_set_legacy_reset(dc, oxcore_pci_reset);
    set_bit(DEVICE_CATEGORY_MISC, dc->categories);
}

static const TypeInfo oxcore_pci_info = {
    .name = TYPE_OXCORE_PCI,
    .parent = TYPE_PCI_DEVICE,
    .instance_size = sizeof(OxcorePciState),
    .instance_init = oxcore_pci_instance_init,
    .class_init = oxcore_pci_class_init,
    .interfaces = (const InterfaceInfo[]) {
        { INTERFACE_CONVENTIONAL_PCI_DEVICE },
        { },
    },
};

static void oxcore_pci_register_types(void)
{
    type_register_static(&oxcore_pci_info);
}

type_init(oxcore_pci_register_types)

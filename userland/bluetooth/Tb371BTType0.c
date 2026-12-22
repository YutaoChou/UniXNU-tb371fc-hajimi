/* SPDX-License-Identifier: BSD-3-Clause */
/* Type-0 (THIRD_PARTY_DONGLE) capability adapter for audited iPadOS 17.7.11 (21H461)
 * non-PAC arm64 /usr/sbin/bluetoothd (UUID 0F836381-D07B-36E4-9DBB-8A44782B9C14).
 *
 * Loaded via an appended LC_LOAD_DYLIB (/usr/lib/QcaBTType0.dylib); the constructor
 * installs publish() and prepare_advertising() into two unused RW pointer slots at
 * the zero-fill tail of bluetoothd's __DATA segment (0x100947ff0 / 0x100947ff8).
 * Code pages of bluetoothd are never modified at runtime.
 *
 * When initCmdReadLeLocalSupportedFeaturesCB finishes, publish() derives standard
 * BT 5.x capabilities from the real HCI Read Local Supported Commands bitmap
 * (0x100945820, 50 bytes, indexed by descriptors at 0x100925dc0, 0x109 entries)
 * and LE Read Local Supported Features (0x1009457b4), updates:
 *   - an RW copy of BTControllerModel's vtable (0x1008db430, 416 slots),
 *   - BTControllerModel::SupportsMultipleAdvertising (+0xa0),
 *   - the Configuration capability caches (0x10093e8b0..0x10093ea38, 0x100927a68),
 *   - the lower-layer HCI selection flags (keeping Apple vendor scan VSCs disabled
 *     while enabling standard HCI 0x2041/0x2042 extended scanning),
 * and queries real LE Read Number of Supported Advertising Sets (0x203B, id 0xd1),
 * clamped to the static 5-entry (35-byte) advertising set array capacity.
 */

#include <mach-o/dyld.h>
#include <mach-o/loader.h>
#include <os/log.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

static const uint8_t expected_uuid[16] = {
    0x0f, 0x83, 0x63, 0x81, 0xd0, 0x7b, 0x36, 0xe4,
    0x9d, 0xbb, 0x8a, 0x44, 0x78, 0x2b, 0x9c, 0x14,
};

static intptr_t slide;
static os_log_t logger;
#define AT(address) ((void *)((uintptr_t)(address) + slide))

/* Audited 21H461 /usr/sbin/bluetoothd virtual addresses (non-PAC arm64) */
#define SLOT_PUBLISH            0x100947ff0ULL
#define SLOT_PREPARE_ADV        0x100947ff8ULL

#define SUPPORT_TABLE           0x100945820ULL  /* 50 bytes (0x32), readLocalSupportedCommandsCompleteCB */
#define SUPPORT_TABLE_BYTES     50U
#define LE_FEATURES             0x1009457b4ULL  /* 8 bytes, initCmdReadLeLocalSupportedFeaturesCB */
#define DESCRIPTORS             0x100925dc0ULL  /* 24 bytes/entry: +2 opcode, +4 (byte<<8)|mask */
#define DESCRIPTOR_COUNT        0x109U          /* 265 entries, checked at 0x10005512c */

#define SUBMIT                  0x100050934ULL  /* (uint32_t id, void *cb, ...) */
#define ADVANCE                 0x100181a48ULL  /* (uint32_t status, const char *step) */
#define CHAIN_FAIL              0x10023e254ULL  /* (void *ctx, uint32_t status) */
#define CHAIN_CONTEXT           0x100930de8ULL
#define INIT_SUBMIT_FLAG        0x100945804ULL
#define FEATURES_STEP_NAME      0x1007a7debULL  /* "initCmdReadLeLocalSupportedFeaturesCB" */

#define MODEL_GETTER            0x10004681cULL
#define MODEL_VTABLE_ORIG       0x1008db430ULL
#define VTABLE_PREFIX           0x10U           /* offset-to-top, RTTI typeinfo */
#define VTABLE_BYTES            0xd00U          /* 416 slots * 8 bytes */
#define MODEL_MULTIPLE_ADV      0xa0U           /* nonvirtual SupportsMultipleAdvertising byte */

/* Verified BTControllerModel vtable offsets */
#define VT_EXT_ADV              0x708U
#define VT_PERIODIC_ADV         0x710U
#define VT_PERIODIC_SYNC        0x718U
#define VT_PAST_SEND            0x720U
#define VT_PAST_RECV            0x728U
#define VT_EXT_SCAN             0x778U
#define VT_ENH_CONNECTION       0x780U
#define VT_SPEC_ADV             0x788U
#define VT_CODED_PHY            0x810U
#define VT_PHY_2M               0x818U
#define VT_ADV_SETS             0xbb8U

/* Verified Configuration capability cache bytes */
#define CACHE_EXT_SCAN          0x10093e8b0ULL
#define CACHE_EXT_ADV           0x10093e8c0ULL
#define CACHE_PERIODIC_ADV      0x10093e8d0ULL
#define CACHE_PERIODIC_SYNC     0x10093e8e0ULL
#define CACHE_PAST_SEND         0x10093e8f0ULL
#define CACHE_PAST_RECV         0x10093e900ULL
#define CACHE_CODED_PHY         0x10093e9e0ULL
#define CACHE_SPEC_ADV          0x10093ea28ULL
#define CACHE_ENH_CONNECTION    0x10093ea38ULL
#define CACHE_PHY_2M            0x100927a68ULL

/* Verified lower-layer stack setters (from initCoreStack 0x10045a1b0..0x10045a278) */
#define SET_SPEC_ADV            0x1001f368cULL  /* -> 0x100936549 */
#define SET_EXT_ADV             0x1001f3698ULL  /* -> 0x100936588 (+ sets 0x100936549 if true) */
#define SET_ADV_HANDLES         0x1001f36b4ULL  /* -> 0x1009323a0 */
#define SET_PERIODIC_ADV        0x1001f4c18ULL  /* -> 0x100936590 */
#define SET_PERIODIC_SYNC       0x100105c34ULL  /* -> 0x10092ce58 */
#define SET_ENH_CONNECTION      0x100204898ULL  /* -> 0x1009373b9 */
/* On 21H461: 0x100216ee0 (0x10093c32e) selects standard HCI 0x2041/0x2042 when 0x32d is 0;
 * 0x100216f34 (0x10093c32d), 0x100216f4c (0x32c), 0x100216f60 (0x32b), 0x100216f6c (0x330)
 * gate Apple vendor scan VSCs (0x10000d0d4 / 0x100007eb8) and must stay false for type 0. */
#define SET_EXT_SCAN_STD        0x100216ee0ULL  /* -> 0x10093c32e: standard 0x2041 / 0x2042 */
#define SET_EXT_SCAN_VSC        0x100216f34ULL  /* -> 0x10093c32d: Apple vendor scan VSC */
#define SET_SCAN_VSC_32C        0x100216f4cULL  /* -> 0x10093c32c */
#define SET_SCAN_VSC_32B        0x100216f60ULL  /* -> 0x10093c32b */
#define SET_SCAN_VSC_330        0x100216f6cULL  /* -> 0x10093c330 */
#define SET_CODED_SCAN          0x100217018ULL  /* -> 0x10093c329 */

#define ID_READ_NUM_ADV_SETS    0xd1U           /* opcode 0x203B */
#define ADV_SET_ARRAY_CAPACITY  5U              /* 0x1001f3410: __memset_chk bound 0x23 = 35 = 5*7 */
#define BROADCASTER_MODE        0x88U           /* 0: multiple sets, 1: legacy single set */

static struct {
    bool ext_adv;
    bool ext_scan;
    bool enh_conn;
    bool per_adv;
    bool per_sync;
    bool past_send;
    bool past_recv;
    bool coded;
    bool phy_2m;
    uint32_t adv_sets;
} caps;

static bool query_pending;

static bool command_supported(uint16_t opcode)
{
    const uint8_t *table = (const uint8_t *)AT(SUPPORT_TABLE);
    const uint8_t *d = (const uint8_t *)AT(DESCRIPTORS);
    for (unsigned i = 0; i < DESCRIPTOR_COUNT; ++i, d += 24) {
        uint16_t op, bit;
        memcpy(&op, d + 2, sizeof(op));
        if (op == opcode) {
            memcpy(&bit, d + 4, sizeof(bit));
            return (bit >> 8) < SUPPORT_TABLE_BYTES && (table[bit >> 8] & (bit & 0xffU));
        }
    }
    return false;
}

static bool commands_supported(const uint16_t *ops, unsigned n)
{
    for (unsigned i = 0; i < n; ++i) {
        if (!command_supported(ops[i])) {
            return false;
        }
    }
    return true;
}

static bool get_ext_adv(void *self) { (void)self; return caps.ext_adv; }
static bool get_ext_scan(void *self) { (void)self; return caps.ext_scan; }
static bool get_enh_conn(void *self) { (void)self; return caps.enh_conn; }
static bool get_per_adv(void *self) { (void)self; return caps.per_adv; }
static bool get_per_sync(void *self) { (void)self; return caps.per_sync; }
static bool get_past_send(void *self) { (void)self; return caps.past_send; }
static bool get_past_recv(void *self) { (void)self; return caps.past_recv; }
static bool get_coded(void *self) { (void)self; return caps.coded; }
static bool get_phy_2m(void *self) { (void)self; return caps.phy_2m; }
static uint32_t get_adv_sets(void *self) { (void)self; return caps.adv_sets; }

static void *model_vtable[(VTABLE_PREFIX + VTABLE_BYTES) / sizeof(void *)];

static void publish_model(void)
{
    void *(*model)(void) = (void *(*)(void))AT(MODEL_GETTER);
    void ***object = (void ***)model();
    if (!object) {
        os_log_error(logger, "type0: MODEL_GETTER returned NULL");
        return;
    }
    void **original = *object;
    void **custom = model_vtable + VTABLE_PREFIX / sizeof(void *);
    if (original != custom) {
        if (original != (void **)AT(MODEL_VTABLE_ORIG)) {
            os_log_error(logger, "type0: unexpected model vtable %p", original);
            return;
        }
        memcpy(model_vtable, (char *)original - VTABLE_PREFIX, sizeof(model_vtable));
        custom[VT_EXT_ADV / 8] = (void *)get_ext_adv;
        custom[VT_SPEC_ADV / 8] = (void *)get_ext_adv;
        custom[VT_PERIODIC_ADV / 8] = (void *)get_per_adv;
        custom[VT_PERIODIC_SYNC / 8] = (void *)get_per_sync;
        custom[VT_PAST_SEND / 8] = (void *)get_past_send;
        custom[VT_PAST_RECV / 8] = (void *)get_past_recv;
        custom[VT_EXT_SCAN / 8] = (void *)get_ext_scan;
        custom[VT_ENH_CONNECTION / 8] = (void *)get_enh_conn;
        custom[VT_CODED_PHY / 8] = (void *)get_coded;
        custom[VT_PHY_2M / 8] = (void *)get_phy_2m;
        custom[VT_ADV_SETS / 8] = (void *)get_adv_sets;
        *object = custom;
    }

    *(uint8_t *)AT(CACHE_EXT_SCAN) = caps.ext_scan;
    *(uint8_t *)AT(CACHE_PERIODIC_ADV) = caps.per_adv;
    *(uint8_t *)AT(CACHE_PERIODIC_SYNC) = caps.per_sync;
    *(uint8_t *)AT(CACHE_PAST_SEND) = caps.past_send;
    *(uint8_t *)AT(CACHE_PAST_RECV) = caps.past_recv;
    *(uint8_t *)AT(CACHE_CODED_PHY) = caps.coded;
    *(uint8_t *)AT(CACHE_ENH_CONNECTION) = caps.enh_conn;
    *(uint8_t *)AT(CACHE_PHY_2M) = caps.phy_2m;
}

static void publish_advertising(void)
{
    void *(*model)(void) = (void *(*)(void))AT(MODEL_GETTER);
    uint8_t *m = (uint8_t *)model();
    if (m) {
        m[MODEL_MULTIPLE_ADV] = caps.ext_adv;
    }
    *(uint8_t *)AT(CACHE_EXT_ADV) = caps.ext_adv;
    *(uint8_t *)AT(CACHE_SPEC_ADV) = caps.ext_adv;
    *(uint8_t *)AT(CACHE_PERIODIC_ADV) = caps.per_adv;
    ((void (*)(bool))AT(SET_EXT_ADV))(caps.ext_adv);
    ((void (*)(bool))AT(SET_SPEC_ADV))(caps.ext_adv);
    ((void (*)(uint32_t))AT(SET_ADV_HANDLES))(caps.adv_sets);
    ((void (*)(bool))AT(SET_PERIODIC_ADV))(caps.per_adv);
    os_log(logger, "type0: extended advertising=%d sets=%u periodic_adv=%d",
           caps.ext_adv, caps.adv_sets, caps.per_adv);
}

static void prepare_advertising(void *broadcaster)
{
    uint32_t mode = caps.ext_adv ? 0U : 1U;
    memcpy((uint8_t *)broadcaster + BROADCASTER_MODE, &mode, sizeof(mode));
    os_log(logger, "type0: broadcaster mode=%u sets=%u", mode, caps.adv_sets);
}

static void advance(uint32_t status, const char *step)
{
    ((void (*)(uint32_t, const char *))AT(ADVANCE))(status, step);
}

static void read_adv_sets_complete(uint32_t status, uint32_t sets)
{
    if (!query_pending) {
        return;
    }
    query_pending = false;
    if (status) {
        os_log_error(logger, "type0: LE Read Number of Supported Advertising Sets status=%u", status);
        caps.ext_adv = false;
        caps.per_adv = false;
        caps.adv_sets = 0;
        publish_advertising();
        advance(status, "initCmdReadNumAdvSets");
        return;
    }
    caps.adv_sets = sets < ADV_SET_ARRAY_CAPACITY ? sets : ADV_SET_ARRAY_CAPACITY;
    if (caps.adv_sets == 0) {
        caps.ext_adv = false;
        caps.per_adv = false;
    }
    publish_advertising();
    advance(0, "initCmdReadNumAdvSets");
}

static void publish(void)
{
    uint64_t f = 0;
    memcpy(&f, AT(LE_FEATURES), sizeof(f));

    static const uint16_t adv[] = {0x2035, 0x2036, 0x2037, 0x2038, 0x2039, 0x203a, 0x203b, 0x203c, 0x203d};
    static const uint16_t scan[] = {0x2041, 0x2042};
    static const uint16_t per_adv[] = {0x203e, 0x203f, 0x2040};
    static const uint16_t per_sync[] = {0x2044, 0x2045, 0x2046};
    static const uint16_t past_send[] = {0x205a, 0x205b};
    static const uint16_t past_recv[] = {0x2059, 0x205c, 0x205d};

    caps.ext_adv = ((f >> 12) & 1U) && commands_supported(adv, 9);
    caps.ext_scan = commands_supported(scan, 2);
    caps.enh_conn = command_supported(0x2043);
    caps.per_adv = caps.ext_adv && ((f >> 13) & 1U) && commands_supported(per_adv, 3);
    caps.per_sync = ((f >> 13) & 1U) && commands_supported(per_sync, 3);
    caps.past_send = ((f >> 24) & 1U) && commands_supported(past_send, 2);
    caps.past_recv = ((f >> 25) & 1U) && commands_supported(past_recv, 3);
    caps.coded = caps.ext_scan && ((f >> 11) & 1U);
    caps.phy_2m = ((f >> 8) & 1U) && command_supported(0x2030) && command_supported(0x2032);
    caps.adv_sets = 0;

    os_log(logger,
           "type0: LE features=0x%016llx ext_adv=%d ext_scan=%d enh_conn=%d per_adv=%d per_sync=%d coded=%d phy2m=%d",
           (unsigned long long)f, caps.ext_adv, caps.ext_scan, caps.enh_conn,
           caps.per_adv, caps.per_sync, caps.coded, caps.phy_2m);

    /* Standard HCI extended scanning (0x2041/0x2042) with all Apple vendor scan VSCs off */
    ((void (*)(bool))AT(SET_EXT_SCAN_VSC))(false);
    ((void (*)(bool))AT(SET_SCAN_VSC_32C))(false);
    ((void (*)(bool))AT(SET_SCAN_VSC_32B))(false);
    ((void (*)(bool))AT(SET_SCAN_VSC_330))(false);
    ((void (*)(bool))AT(SET_EXT_SCAN_STD))(caps.ext_scan);
    ((void (*)(bool))AT(SET_ENH_CONNECTION))(caps.enh_conn);
    ((void (*)(bool))AT(SET_CODED_SCAN))(caps.coded);
    ((void (*)(bool))AT(SET_PERIODIC_ADV))(caps.per_adv);
    ((void (*)(bool))AT(SET_PERIODIC_SYNC))(caps.per_sync);
    publish_model();

    if (!caps.ext_adv) {
        publish_advertising();
        advance(0, (const char *)AT(FEATURES_STEP_NAME));
        return;
    }

    query_pending = true;
    volatile uint8_t *flag = (volatile uint8_t *)AT(INIT_SUBMIT_FLAG);
    uint8_t prev = *flag;
    *flag = 1;
    uint32_t err = ((uint32_t (*)(uint32_t, void *))AT(SUBMIT))(
        ID_READ_NUM_ADV_SETS, (void *)read_adv_sets_complete);
    *flag = prev;
    if (err) {
        query_pending = false;
        os_log_error(logger, "type0: submit 0x203B returned 0x%x", err);
        ((void (*)(void *, uint32_t))AT(CHAIN_FAIL))(*(void **)AT(CHAIN_CONTEXT), err);
    }
}

__attribute__((constructor)) static void type0_init(void)
{
    logger = os_log_create("com.apple.bluetooth", "Tb371Type0");
    const struct mach_header_64 *header = (const struct mach_header_64 *)_dyld_get_image_header(0);
    if (!header || header->magic != MH_MAGIC_64) {
        return;
    }
    const uint8_t *lc = (const uint8_t *)(header + 1);
    const uint8_t *end = lc + header->sizeofcmds;
    bool match = false;
    for (uint32_t i = 0; i < header->ncmds; ++i) {
        if ((size_t)(end - lc) < sizeof(struct load_command)) {
            return;
        }
        const struct load_command *c = (const struct load_command *)lc;
        if (c->cmdsize < sizeof(*c) || c->cmdsize > (size_t)(end - lc)) {
            return;
        }
        if (c->cmd == LC_UUID && c->cmdsize == sizeof(struct uuid_command)) {
            match = memcmp(((const struct uuid_command *)c)->uuid, expected_uuid, sizeof(expected_uuid)) == 0;
        }
        lc += c->cmdsize;
    }
    if (!match) {
        os_log_error(logger, "type0: main image UUID does not match audited 21H461 bluetoothd");
        return;
    }
    slide = _dyld_get_image_vmaddr_slide(0);
    *(void **)AT(SLOT_PUBLISH) = (void *)publish;
    *(void **)AT(SLOT_PREPARE_ADV) = (void *)prepare_advertising;
    os_log(logger, "type0: installed hooks into 21H461 bluetoothd (slide=0x%lx)", (unsigned long)slide);
}

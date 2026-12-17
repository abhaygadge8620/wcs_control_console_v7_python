/*
 * @file tracker.c
 * @brief Stateful synchronizer for MD-400 tracker (Table 10).
 */

#include "tracker.h"
#include "camera_iface.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "api2_mcast_win.h"

#define TSM_MAX_TOPIC_LEN   (192U)

static char s_root[TSM_MAX_TOPIC_LEN] = "OWL/TRACKER";
static uint32_t s_refresh_ms = 1000U;
static uint32_t s_last_refresh = 0U;

static tracker_state_t s_state;
static tracker_state_t s_last_published;
static owl_cam_t *g_tracker_cam = NULL;

static int s_udp_mcast_enabled = 0;
static uint8_t s_udp_camera_id = 1u;
static uint32_t *s_udp_seq_counter = NULL;

static size_t tsm_bounded_len(const char *s, size_t maxlen);
static void make_topic(char *out, size_t out_sz, const char *leaf1, const char *leaf2);
static void publish_kv(const char *branch, const char *name, const char *val);
static void publish_leaf_u(const char *path, unsigned v);
static void force_publish_all(void);

static int tracker_cam_is_valid(uint8_t cam);
static int tracker_coord_mode_is_valid(uint8_t mode);
static int tracker_detect_mode_is_valid(uint8_t mode);
static int tracker_auto_mode_is_valid(uint8_t mode);
static int tracker_disable_mask_is_valid(uint8_t disable_mask);

static size_t tsm_bounded_len(const char *s, size_t maxlen)
{
    size_t i = 0U;
    if (s == NULL) {
        return 0U;
    }
    while ((i < maxlen) && (s[i] != '\0')) {
        i++;
    }
    return i;
}

void tracker_bind_cam(void *cam_handle)
{
    g_tracker_cam = (owl_cam_t *)cam_handle;
}

static int tracker_cam_is_valid(uint8_t cam)
{
    return (cam == OWL_TRACK_CAM_THERMAL) ||
           (cam == OWL_TRACK_CAM_LOW_LIGHT) ||
           (cam == OWL_TRACK_CAM_DAY);
}

static int tracker_coord_mode_is_valid(uint8_t mode)
{
    return (mode == OWL_TRK_COORD_START) || (mode == OWL_TRK_COORD_STOP);
}

static int tracker_detect_mode_is_valid(uint8_t mode)
{
    return (mode >= OWL_TRK_DETECT_DRONE) && (mode <= OWL_TRK_DETECT_FIGHTERJET);
}

static int tracker_auto_mode_is_valid(uint8_t mode)
{
    return (mode == OWL_TRK_AUTO_NONE) ||
           (mode == OWL_TRK_AUTO_DRONE) ||
           (mode == OWL_TRK_AUTO_BIRD) ||
           (mode == OWL_TRK_AUTO_FIGHTERJET) ||
           (mode == OWL_TRK_AUTO_ALL);
}

static int tracker_disable_mask_is_valid(uint8_t disable_mask)
{
    const uint8_t valid_bits = (uint8_t)(OWL_TRK_DISABLE_THERMAL |
                                         OWL_TRK_DISABLE_LOW_LIGHT |
                                         OWL_TRK_DISABLE_DAY);

    return ((disable_mask & valid_bits) != 0u) &&
           ((disable_mask & (uint8_t)(~valid_bits)) == 0u);
}

int camera_iface_read_tracker(tracker_state_t *out_state)
{
    int rc;

    if ((out_state == NULL) || (g_tracker_cam == NULL)) {
        return OWL_ERR_ARG;
    }

    rc = owl_tracker_read_all(out_state);
    if (rc == OWL_OK) {
        return OWL_OK;
    }

    if ((rc == OWL_ERR_IO) || (rc == OWL_ERR_PROTO)) {
        rc = owl_tracker_read_all(out_state);
        if (rc == OWL_OK) {
            return OWL_OK;
        }
        if ((rc == OWL_ERR_IO) || (rc == OWL_ERR_PROTO)) {
            rc = owl_tracker_read_all(out_state);
        }
    }

    return rc;
}

int camera_iface_cmd_w6(uint8_t mode_value)
{
    tracker_state_t st;
    const uint8_t new_mode = (mode_value != 0u) ? OWL_TRK_MODE_ON : OWL_TRK_MODE_OFF;
    int rc;

    if (g_tracker_cam == NULL) {
        return OWL_ERR_ARG;
    }

    rc = owl_tracker_read_all(&st);
    if (rc != OWL_OK) {
        return rc;
    }

    return owl_tracker_set_coord(st.coord_cam_id, st.coord_x, st.coord_y, new_mode);
}

int camera_iface_cmd_w7(uint8_t disable_mask)
{
    tracker_state_t st;
    uint8_t cam_bit = 0u;
    int rc;

    if (g_tracker_cam == NULL) {
        return OWL_ERR_ARG;
    }
    if (tracker_disable_mask_is_valid(disable_mask) == 0) {
        return OWL_ERR_ARG;
    }

    rc = owl_tracker_read_all(&st);
    if (rc != OWL_OK) {
        return rc;
    }

    if (st.coord_cam_id == OWL_TRACK_CAM_THERMAL) {
        cam_bit = OWL_TRK_DISABLE_THERMAL;
    } else if (st.coord_cam_id == OWL_TRACK_CAM_LOW_LIGHT) {
        cam_bit = OWL_TRK_DISABLE_LOW_LIGHT;
    } else if (st.coord_cam_id == OWL_TRACK_CAM_DAY) {
        cam_bit = OWL_TRK_DISABLE_DAY;
    } else {
        return OWL_ERR_PROTO;
    }

    if ((disable_mask & cam_bit) == 0u) {
        return OWL_OK;
    }

    return owl_tracker_set_coord(st.coord_cam_id, st.coord_x, st.coord_y, OWL_TRK_MODE_OFF);
}

int owl_tracker_mode_on(uint8_t cam, uint16_t x, uint16_t y)
{
    return owl_tracker_set_coord(cam, x, y, OWL_TRK_MODE_ON);
}

int owl_tracker_mode_off(uint8_t cam, uint16_t x, uint16_t y)
{
    return owl_tracker_set_coord(cam, x, y, OWL_TRK_MODE_OFF);
}

int owl_tracker_set_coord(uint8_t cam, uint16_t x, uint16_t y, uint8_t mode)
{
    uint8_t b[6];

    if (g_tracker_cam == NULL) {
        return OWL_ERR_ARG;
    }
    if ((tracker_cam_is_valid(cam) == 0) || (tracker_coord_mode_is_valid(mode) == 0)) {
        return OWL_ERR_ARG;
    }

    b[0] = cam;
    b[1] = (uint8_t)(x >> 8);
    b[2] = (uint8_t)(x & 0xFFu);
    b[3] = (uint8_t)(y >> 8);
    b[4] = (uint8_t)(y & 0xFFu);
    b[5] = mode;
    return owl_cam_write(g_tracker_cam, OWL_IFACE_TRACKER, OWL_ADDR_TRK_SET_COORD, b, 6u);
}

int owl_tracker_set_box(uint8_t cam, uint8_t w, uint8_t h)
{
    uint8_t b[3];

    if (g_tracker_cam == NULL) {
        return OWL_ERR_ARG;
    }
    if ((tracker_cam_is_valid(cam) == 0) || (w == 0u) || (h == 0u)) {
        return OWL_ERR_ARG;
    }

    b[0] = cam;
    b[1] = w;
    b[2] = h;
    return owl_cam_write(g_tracker_cam, OWL_IFACE_TRACKER, OWL_ADDR_TRK_SET_BOX, b, 3u);
}

int owl_tracker_set_mode(uint8_t cam, uint8_t mode)
{
    uint8_t b[2];

    if (g_tracker_cam == NULL) {
        return OWL_ERR_ARG;
    }
    if ((tracker_cam_is_valid(cam) == 0) || (tracker_detect_mode_is_valid(mode) == 0)) {
        return OWL_ERR_ARG;
    }

    b[0] = cam;
    b[1] = mode;
    return owl_cam_write(g_tracker_cam, OWL_IFACE_TRACKER, OWL_ADDR_TRK_SET_MODE, b, 2u);
}

int owl_tracker_set_auto(uint8_t cam, uint8_t mode)
{
    uint8_t b[4];

    if (g_tracker_cam == NULL) {
        return OWL_ERR_ARG;
    }
    if ((tracker_cam_is_valid(cam) == 0) || (tracker_auto_mode_is_valid(mode) == 0)) {
        return OWL_ERR_ARG;
    }

    b[0] = cam;
    b[1] = mode;
    b[2] = 0x01u;
    b[3] = 0x01u;
    return owl_cam_write(g_tracker_cam, OWL_IFACE_TRACKER, OWL_ADDR_TRK_SET_AUTO, b, 4u);
}

int owl_tracker_set_type(uint8_t cam, uint8_t type_code)
{
    uint8_t b[2];

    if (g_tracker_cam == NULL) {
        return OWL_ERR_ARG;
    }
    if (tracker_cam_is_valid(cam) == 0) {
        return OWL_ERR_ARG;
    }

    b[0] = cam;
    b[1] = type_code;
    return owl_cam_write(g_tracker_cam, OWL_IFACE_TRACKER, OWL_ADDR_TRK_SET_TYPE, b, 2u);
}

int owl_tracker_set_search_area(uint8_t cam, uint8_t percent)
{
    uint8_t b[2];

    if (g_tracker_cam == NULL) {
        return OWL_ERR_ARG;
    }
    if ((tracker_cam_is_valid(cam) == 0) || (percent > 100u)) {
        return OWL_ERR_ARG;
    }

    b[0] = cam;
    b[1] = percent;
    return owl_cam_write(g_tracker_cam, OWL_IFACE_TRACKER, OWL_ADDR_TRK_SET_SEARCH_AREA, b, 2u);
}

int owl_tracker_set_confidence(uint8_t cam, uint8_t tenths)
{
    uint8_t b[2];

    if (g_tracker_cam == NULL) {
        return OWL_ERR_ARG;
    }
    if ((tracker_cam_is_valid(cam) == 0) || (tenths > 10u)) {
        return OWL_ERR_ARG;
    }

    b[0] = cam;
    b[1] = tenths;
    return owl_cam_write(g_tracker_cam, OWL_IFACE_TRACKER, OWL_ADDR_TRK_SET_CONFIDENCE, b, 2u);
}

int owl_tracker_set_bbox_stabilizer(uint8_t mode)
{
    if (g_tracker_cam == NULL) {
        return OWL_ERR_ARG;
    }
    if ((mode != 0x01u) && (mode != 0x02u)) {
        return OWL_ERR_ARG;
    }

    return owl_cam_write(g_tracker_cam, OWL_IFACE_TRACKER, OWL_ADDR_TRK_SET_BBOX_STAB, &mode, 1u);
}

int owl_tracker_read_all(tracker_state_t *st)
{
    if ((st == NULL) || (g_tracker_cam == NULL)) {
        return OWL_ERR_ARG;
    }

#define RD(_addr, _buf, _len) \
    do { \
        size_t _io = (size_t)(_len); \
        int _rc = owl_cam_read(g_tracker_cam, OWL_IFACE_TRACKER, (_addr), (_buf), &_io); \
        if ((_rc != OWL_OK) || (_io != (size_t)(_len))) { \
            return (_rc != OWL_OK) ? _rc : OWL_ERR_IO; \
        } \
    } while (0)

    {
        uint8_t b[6];
        RD(OWL_ADDR_TRK_SET_COORD, b, 6);
        st->coord_cam_id = b[0];
        st->coord_x = ((uint16_t)b[1] << 8) | b[2];
        st->coord_y = ((uint16_t)b[3] << 8) | b[4];
        st->coord_mode = b[5];
    }

    {
        uint8_t b[3];
        RD(OWL_ADDR_TRK_SET_BOX, b, 3);
        st->box_cam_id = b[0];
        st->box_w = b[1];
        st->box_h = b[2];
    }

    {
        uint8_t b[2];
        RD(OWL_ADDR_TRK_SET_MODE, b, 2);
        st->tmode_cam_id = b[0];
        st->tmode = b[1];
    }

    {
        uint8_t b[4];
        RD(OWL_ADDR_TRK_SET_AUTO, b, 4);
        st->ad_cam_id = b[0];
        st->ad_mode = b[1];
        st->ad_reserved_1 = b[2];
        st->ad_reserved_2 = b[3];
    }

    {
        uint8_t b[2];
        RD(OWL_ADDR_TRK_SET_TYPE, b, 2);
        st->type_cam_id = b[0];
        st->type_code = b[1];
    }

    {
        uint8_t b[2];
        RD(OWL_ADDR_TRK_SET_SEARCH_AREA, b, 2);
        st->sarea_cam_id = b[0];
        st->sarea_percent = b[1];
    }

    {
        uint8_t b[2];
        RD(OWL_ADDR_TRK_SET_CONFIDENCE, b, 2);
        st->conf_cam_id = b[0];
        st->conf_tenths = b[1];
    }

    {
        uint8_t b[1];
        RD(OWL_ADDR_TRK_SET_BBOX_STAB, b, 1);
        st->bbox_stabilizer_mode = b[0];
    }

#undef RD
    return OWL_OK;
}

static void make_topic(char *out, size_t out_sz, const char *leaf1, const char *leaf2)
{
    size_t pos = 0U;
    size_t n = 0U;
    size_t cap = 0U;

    if ((out == NULL) || (out_sz == 0U) || (leaf1 == NULL)) {
        return;
    }

    out[0] = '\0';
    cap = out_sz - 1U;

    n = tsm_bounded_len(s_root, TSM_MAX_TOPIC_LEN);
    if (n > cap) { n = cap; }
    (void)memcpy(&out[pos], s_root, n);
    pos += n;

    if (pos < cap) { out[pos++] = '/'; }

    n = tsm_bounded_len(leaf1, TSM_MAX_TOPIC_LEN);
    if (n > (cap - pos)) { n = (cap - pos); }
    (void)memcpy(&out[pos], leaf1, n);
    pos += n;

    if (leaf2 != NULL) {
        if (pos < cap) { out[pos++] = '/'; }
        n = tsm_bounded_len(leaf2, TSM_MAX_TOPIC_LEN);
        if (n > (cap - pos)) { n = (cap - pos); }
        (void)memcpy(&out[pos], leaf2, n);
        pos += n;
    }

    out[pos] = '\0';
}

static void publish_kv(const char *branch, const char *name, const char *val)
{
    char topic[TSM_MAX_TOPIC_LEN];

    if ((branch == NULL) || (name == NULL) || (val == NULL)) {
        return;
    }

    make_topic(topic, sizeof(topic), branch, name);
    if ((s_udp_mcast_enabled != 0) && (s_udp_seq_counter != NULL)) {
        (void)api2_send_tlm1((*s_udp_seq_counter)++, s_udp_camera_id, topic, val);
    }
}

void tracker_set_udp_mcast(bool enabled, uint8_t camera_id, uint32_t *seq_counter)
{
    s_udp_mcast_enabled = (enabled != false) ? 1 : 0;
    s_udp_camera_id = camera_id;
    s_udp_seq_counter = seq_counter;
}

static void publish_leaf_u(const char *path, unsigned v)
{
    char buf[16];
    (void)snprintf(buf, sizeof(buf), "%u", v);
    publish_kv("STATE", path, buf);
}

static void force_publish_all(void)
{
    publish_leaf_u("COORD/CAM_ID", s_state.coord_cam_id);
    publish_leaf_u("COORD/X", s_state.coord_x);
    publish_leaf_u("COORD/Y", s_state.coord_y);
    publish_leaf_u("COORD/MODE", s_state.coord_mode);

    publish_leaf_u("BOX/CAM_ID", s_state.box_cam_id);
    publish_leaf_u("BOX/WIDTH", s_state.box_w);
    publish_leaf_u("BOX/HEIGHT", s_state.box_h);

    publish_leaf_u("TRACK_MODE/CAM_ID", s_state.tmode_cam_id);
    publish_leaf_u("TRACK_MODE/MODE", s_state.tmode);

    publish_leaf_u("AUTO_DETECT/CAM_ID", s_state.ad_cam_id);
    publish_leaf_u("AUTO_DETECT/MODE", s_state.ad_mode);
    publish_leaf_u("AUTO_DETECT/RESERVED_1", s_state.ad_reserved_1);
    publish_leaf_u("AUTO_DETECT/RESERVED_2", s_state.ad_reserved_2);

    publish_leaf_u("TYPE/CAM_ID", s_state.type_cam_id);
    publish_leaf_u("TYPE/CODE", s_state.type_code);

    publish_leaf_u("SEARCH_AREA/CAM_ID", s_state.sarea_cam_id);
    publish_leaf_u("SEARCH_AREA/PERCENT", s_state.sarea_percent);

    publish_leaf_u("CONFIDENCE/CAM_ID", s_state.conf_cam_id);
    publish_leaf_u("CONFIDENCE/TENTHS", s_state.conf_tenths);
    publish_leaf_u("BBOX_STABILIZER/MODE", s_state.bbox_stabilizer_mode);

    s_last_published = s_state;
}

tsm_status_t tracker_sm_init(const char *telemetry_root, uint32_t refresh_period_ms)
{
    if ((telemetry_root != NULL) && (telemetry_root[0] != '\0')) {
        (void)snprintf(s_root, sizeof(s_root), "%s", telemetry_root);
        s_root[sizeof(s_root) - 1U] = '\0';
    }

    s_refresh_ms = (refresh_period_ms != 0U) ? refresh_period_ms : 1000U;
    s_last_refresh = 0U;

    if (owl_tracker_read_all(&s_state) != 0) {
        (void)memset(&s_state, 0, sizeof(s_state));
        (void)memset(&s_last_published, 0, sizeof(s_last_published));
        force_publish_all();
        return TSM_ERR_IO;
    }

    (void)memset(&s_last_published, 0, sizeof(s_last_published));
    force_publish_all();
    return TSM_OK;
}

tsm_status_t tracker_sm_poll(uint32_t now_ms)
{
    if ((now_ms - s_last_refresh) >= s_refresh_ms) {
        if (owl_tracker_read_all(&s_state) == 0) {
            /* Periodic authoritative push for continuous multicast state output. */
            force_publish_all();
        }
        s_last_refresh = now_ms;
    }

    return TSM_OK;
}

tsm_status_t tracker_sm_get_state(tracker_state_t *out)
{
    if (out == NULL) {
        return TSM_ERR_BAD_ARG;
    }
    *out = s_state;
    return TSM_OK;
}

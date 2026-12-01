/*
 * kb-esb wire format: encode / decode. See include/kb_esb/proto.h.
 */
#include <errno.h>
#include <string.h>

#include <kb_esb/proto.h>

#define VERSION_SHIFT 6
#define FLAGS_MASK 0x3F

int kb_esb_uplink_encode(const struct kb_esb_uplink *ul, uint8_t *buf, size_t cap) {
    bool evt = ul->flags & KB_ESB_UL_EVT;
    size_t len = KB_ESB_UL_HDR + KB_ESB_KEY_BYTES + (evt ? 1u + ul->evt_len : 0u);

    if ((ul->flags & ~FLAGS_MASK) || (evt && ul->evt_len > KB_ESB_EVT_MAX) || len > cap ||
        len > KB_ESB_PDU_MAX) {
        return -EINVAL;
    }

    buf[0] = (uint8_t)((KB_ESB_PROTO_VERSION << VERSION_SHIFT) | ul->flags);
    buf[1] = ul->session;
    buf[2] = ul->cs_echo;
    buf[3] = ul->cmd_ack;
    buf[4] = ul->evt_seq;
    buf[5] = (uint8_t)(ul->age & 0xFF);
    buf[6] = (uint8_t)(ul->age >> 8);
    memcpy(&buf[KB_ESB_UL_HDR], ul->keys, KB_ESB_KEY_BYTES);
    if (evt) {
        buf[KB_ESB_UL_HDR + KB_ESB_KEY_BYTES] = ul->evt_type;
        memcpy(&buf[KB_ESB_UL_HDR + KB_ESB_KEY_BYTES + 1], ul->evt, ul->evt_len);
    }
    return (int)len;
}

int kb_esb_uplink_decode(const uint8_t *buf, size_t len, struct kb_esb_uplink *ul) {
    if (len < KB_ESB_UL_HDR + KB_ESB_KEY_BYTES || len > KB_ESB_PDU_MAX ||
        (buf[0] >> VERSION_SHIFT) != KB_ESB_PROTO_VERSION || buf[1] == 0) {
        return -EINVAL;
    }

    ul->flags = buf[0] & FLAGS_MASK;
    ul->session = buf[1];
    ul->cs_echo = buf[2];
    ul->cmd_ack = buf[3];
    ul->evt_seq = buf[4];
    ul->age = (uint16_t)(buf[5] | (buf[6] << 8));
    memcpy(ul->keys, &buf[KB_ESB_UL_HDR], KB_ESB_KEY_BYTES);

    size_t rest = len - KB_ESB_UL_HDR - KB_ESB_KEY_BYTES;
    if (ul->flags & KB_ESB_UL_EVT) {
        if (rest < 1 || rest - 1 > KB_ESB_EVT_MAX) {
            return -EINVAL;
        }
        ul->evt_type = buf[KB_ESB_UL_HDR + KB_ESB_KEY_BYTES];
        ul->evt_len = (uint8_t)(rest - 1);
        memcpy(ul->evt, &buf[KB_ESB_UL_HDR + KB_ESB_KEY_BYTES + 1], ul->evt_len);
    } else {
        if (rest != 0) {
            return -EINVAL;
        }
        ul->evt_type = 0;
        ul->evt_len = 0;
    }
    return 0;
}

int kb_esb_downlink_encode(const struct kb_esb_downlink *dl, uint8_t *buf, size_t cap) {
    bool cmd = dl->flags & KB_ESB_DL_CMD;
    size_t len = KB_ESB_DL_HDR + (cmd ? 1u + dl->cmd_len : 0u);

    if ((dl->flags & ~FLAGS_MASK) || (cmd && dl->cmd_len > KB_ESB_CMD_MAX) || len > cap ||
        len > KB_ESB_PDU_MAX) {
        return -EINVAL;
    }

    buf[0] = (uint8_t)((KB_ESB_PROTO_VERSION << VERSION_SHIFT) | dl->flags);
    buf[1] = dl->session;
    buf[2] = dl->cmd_seq;
    if (cmd) {
        buf[KB_ESB_DL_HDR] = dl->cmd_type;
        memcpy(&buf[KB_ESB_DL_HDR + 1], dl->cmd, dl->cmd_len);
    }
    return (int)len;
}

int kb_esb_downlink_decode(const uint8_t *buf, size_t len, struct kb_esb_downlink *dl) {
    if (len < KB_ESB_DL_HDR || len > KB_ESB_PDU_MAX ||
        (buf[0] >> VERSION_SHIFT) != KB_ESB_PROTO_VERSION || buf[1] == 0) {
        return -EINVAL;
    }

    dl->flags = buf[0] & FLAGS_MASK;
    dl->session = buf[1];
    dl->cmd_seq = buf[2];

    size_t rest = len - KB_ESB_DL_HDR;
    if (dl->flags & KB_ESB_DL_CMD) {
        if (rest < 1 || rest - 1 > KB_ESB_CMD_MAX) {
            return -EINVAL;
        }
        dl->cmd_type = buf[KB_ESB_DL_HDR];
        dl->cmd_len = (uint8_t)(rest - 1);
        memcpy(dl->cmd, &buf[KB_ESB_DL_HDR + 1], dl->cmd_len);
    } else {
        if (rest != 0) {
            return -EINVAL;
        }
        dl->cmd_type = 0;
        dl->cmd_len = 0;
    }
    return 0;
}

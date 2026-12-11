// UF1 S2P ("S2 packed") frame - opt-in telemetry profile for iOS and other
// centrals that can't sustain S2's ~71 notifications/s.
//
// Same content as S2 (raw EMG + IMU/MAG/QUAT), but one variable-length notification per
// connection event carries every EMG chunk queued so far plus, when due, the aux26 block.
//
//   off  size  field
//   0    1     type = 0xA2
//              S2P lengths are 8 or 2 (mod 16), so they never collide with the S1/S2
//              lengths 20/26/36/52/60 that existing parsers switch on.
//   1    1     flags: bit0 = aux26 block present at the end
//   2    1     seq: frame counter, +1 per frame (wraps) - gaps = lost frames
//   3    1     n_chunks: number of 8-sample EMG chunks that follow
//   4    4     u32 sample index of the first EMG sample
//   8    16*n  n_chunks * 8 x i16 EMG samples, consecutive (no gaps inside a frame)
//   ..   26    aux26 (acc xyz, gyro xyz, mag xyz, quat wxyz; i16), only if flags bit0
//
// All little-endian. Frame size = 8 + 16*n_chunks (+26). Max 244 B (ATT MTU 247).
// Header-only so the firmware and the host simulator (sim/) share one implementation.
#ifndef UF1_S2P_H
#define UF1_S2P_H

#include <stdint.h>

#define S2P_FRAME_TYPE 0xA2
#define S2P_HEADER_LEN 8
#define S2P_FLAG_AUX 0x01
#define S2P_AUX_LEN 26
#define S2P_CHUNK_SAMPLES 8
#define S2P_CHUNK_BYTES (S2P_CHUNK_SAMPLES * 2)
#define S2P_MAX_FRAME 244
// Smallest useful frame: header + aux, or header + one chunk
#define S2P_MIN_FRAME (S2P_HEADER_LEN + S2P_AUX_LEN)

// Largest frame that still fits one notification in one LL packet:
// ATT MTU - 3 (opcode + handle) and LL payload - 7 (L2CAP 4 + ATT 3).
static inline int s2p_frame_limit(int att_mtu, int ll_max_tx)
{
    int lim = S2P_MAX_FRAME;
    if (att_mtu - 3 < lim)
        lim = att_mtu - 3;
    if (ll_max_tx - 7 < lim)
        lim = ll_max_tx - 7;
    return lim;
}

static inline int s2p_max_chunks(int frame_limit, int with_aux)
{
    int room = frame_limit - S2P_HEADER_LEN - (with_aux ? S2P_AUX_LEN : 0);
    if (room < 0)
        return 0;
    int n = room / S2P_CHUNK_BYTES;
    return n > 255 ? 255 : n;
}

static inline int s2p_put_header(uint8_t *out, uint8_t flags, uint8_t seq, uint8_t n_chunks, uint32_t first_sample)
{
    out[0] = S2P_FRAME_TYPE;
    out[1] = flags;
    out[2] = seq;
    out[3] = n_chunks;
    out[4] = first_sample & 0xFF;
    out[5] = (first_sample >> 8) & 0xFF;
    out[6] = (first_sample >> 16) & 0xFF;
    out[7] = (first_sample >> 24) & 0xFF;
    return S2P_HEADER_LEN;
}

static inline int s2p_put_chunk(uint8_t *out, int pos, const int16_t *samples)
{
    for (int i = 0; i < S2P_CHUNK_SAMPLES; i++)
    {
        out[pos++] = samples[i] & 0xFF;
        out[pos++] = (samples[i] >> 8) & 0xFF;
    }
    return pos;
}

// Receiver side: returns 1 if buf is a well-formed S2P frame
static inline int s2p_is_frame(const uint8_t *buf, int len)
{
    if (len < S2P_HEADER_LEN || buf[0] != S2P_FRAME_TYPE)
        return 0;
    int expect = S2P_HEADER_LEN + buf[3] * S2P_CHUNK_BYTES + ((buf[1] & S2P_FLAG_AUX) ? S2P_AUX_LEN : 0);
    return len == expect;
}

#endif

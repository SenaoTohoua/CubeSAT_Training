#ifndef FORWARD_PROTOCOL_H
#define FORWARD_PROTOCOL_H

#include <stdint.h>
#include <stddef.h>
#include "protocol/lora_protocol.h"

// Forward protocol — encapsulation for store-and-forward.
//
// The OBC forwards an edge device's data by WRAPPING the complete original
// edge packet (verbatim — its header, src_id, and CRC) inside the payload of
// a new packet whose src_id is the OBC. The ground station unwraps to recover
// BOTH identities:
//   outer src_id = OBC       (who forwarded it)
//   inner src_id = edge dev  (who originally produced it)
// and the inner CRC proves the edge data survived the relay uncorrupted.
//
// Packet type is PACKET_RELAY on the wire (the relay/forward concept), while
// the code uses "forward" naming to avoid clashing with the relay ACTUATOR.

#define PACKET_RELAY   0x10   // OBC forwarding a wrapped edge packet

// The whole edge packet becomes the forward packet's payload. If it ever
// exceeds the max payload, we'd need to fragment (chunk) — not implemented.
// This boundary is where chunking would begin.
#define FORWARD_MAX_WRAPPED   LORA_MAX_PAYLOAD

// Wrap a complete edge packet (raw wire bytes) into a forward packet.
//   edge_bytes / edge_len : the original edge packet, verbatim
//   obc_id                : OBC node id (becomes the forward packet's src_id)
//   dst_id                : ground station id
//   seq                   : forward sequence number
//   out_buf / out_size    : destination for the packed forward packet
//   out_len               : actual packed length
// Returns true on success, false if it won't fit (chunking needed) or on error.
bool forward_wrap_edge_packet(const uint8_t* edge_bytes, size_t edge_len,
                              uint16_t obc_id, uint16_t dst_id, uint8_t seq,
                              uint8_t* out_buf, size_t out_size, size_t* out_len);

#endif // FORWARD_PROTOCOL_H
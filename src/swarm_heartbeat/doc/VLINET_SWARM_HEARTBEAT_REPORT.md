# swarm_heartbeat — Technical report (VLINT / VLinT submission)

**Package:** `swarm_heartbeat`  
**Version:** 0.1.0  
**Scope:** Per-robot liveness beacon (`Heartbeat`) and peer registry (`PeerTable`, events, counts).  
**Date:** 2026-04-28  

---

## 1. Executive summary

The `swarm_heartbeat` ROS 2 package provides **decentralized peer discovery and liveness** for a multi-robot swarm. Each robot runs:

1. **`heartbeat_publisher_node`** — publishes periodic `Heartbeat` on `/<robot_id>/swarm/heartbeat`.
2. **`peer_subscriber_node`** — discovers peer heartbeat topics, subscribes, aggregates state, publishes `PeerTable`, `peers_alive_count`, and optional `events`.

Default traffic is **low bandwidth** (tens to a few hundreds of bytes per second per node for heartbeat-related topics, excluding DDS/Zenoh transport overhead). Section 5 documents **serialized message sizes** (measured in this workspace) and **data rate / bandwidth** formulas for typical swarm sizes.

---

## 2. Functional description

### 2.1 heartbeat_publisher_node

| Item | Detail |
|------|--------|
| **Output topic** | `/<robot_id>/<heartbeat_topic_suffix>` (default suffix `swarm/heartbeat`) |
| **Message type** | `swarm_interfaces/Heartbeat` |
| **Rate** | `1 / heartbeat_period_sec` (default **1 Hz** if `heartbeat_period_sec=1.0`) |
| **Content** | `heartbeat=true`, `status=ALIVE`, `robot_id`, `session_id` (restart token from `swarm_common.new_session_id()`), `header.stamp` |
| **On crash/stop** | No farewell message — peers infer **DEAD** via timeout in peer subscriber |

### 2.2 peer_subscriber_node

| Item | Detail |
|------|--------|
| **Discovery** | Timer `heartbeat_discovery_period_sec` (default **1 Hz**) scans `get_topic_names_and_types()` for `/<peer_id>/<suffix>` with type `Heartbeat` |
| **Allowlist** | Parameter `swarm_robot_ids` — if non-empty, only listed `peer_id`s are subscribed |
| **Self** | Subscription skipped for `robot_id == self.robot_id` |
| **Subscriptions** | One `Heartbeat` subscription per eligible peer (reliable QoS, depth 20) |
| **Alive** | `heartbeat` and `status == ALIVE` |
| **Dead** | Explicit non-alive heartbeat, or no message received for **`peer_timeout_sec`** (default 3 s) — checked at **1 Hz** |
| **Outputs** | See §3 |

### 2.3 Status reporting (`swarm_common.StatusReporter`)

Both nodes publish `swarm_interfaces/NodeStatus` on `/<robot_id>/swarm/process_status` at **1 Hz** (default) for operator visibility.

---

## 3. Published topics (data paths)

### 3.1 heartbeat_publisher_node

| Topic pattern | Type | Typical rate |
|---------------|------|----------------|
| `/<robot_id>/swarm/heartbeat` | `Heartbeat` | 1 Hz |
| `/<robot_id>/swarm/process_status` | `NodeStatus` | 1 Hz |

### 3.2 peer_subscriber_node

| Topic pattern | Type | Typical rate |
|---------------|------|----------------|
| `/<robot_id>/swarm/peers` | `PeerTable` | `1 / peers_publish_period_sec` (default **2 Hz** for 0.5 s period) |
| `/<robot_id>/swarm/peers_alive_count` | `std_msgs/UInt32` | same as peers |
| `/<robot_id>/swarm/events` | `std_msgs/String` | **Sporadic** (JOINED / ALIVE / DEAD); ~0 Hz steady state |
| `/<robot_id>/swarm/process_status` | `NodeStatus` | 1 Hz |

**Subscriptions (per peer):** `/<other_id>/swarm/heartbeat` — one stream per discovered peer (default **1 Hz** each).

---

## 4. Traceability matrix

| ID | Requirement | Implementation | Evidence |
|----|-------------|----------------|----------|
| R1 | Broadcast liveness | `heartbeat_publisher_node._tick_alive` | `Heartbeat` on `.../heartbeat` |
| R2 | Detect process restart | `session_id` (new each process run) | `PeerInfo.session_id`, `Heartbeat.session_id` |
| R3 | Discover peers dynamically | `_tick_discover` + regex on topic graph | Logs + `PeerTable` updates |
| R4 | Optional swarm filter | `_allowlist` from `swarm_robot_ids` | Only listed IDs subscribed |
| R5 | No self-tracking | `rid == robot_id` → skip | Self absent from peers table |
| R6 | Death on silence | `_tick_liveness` vs `peer_timeout_sec` | `DEAD`, event string |
| R7 | Death on bad heartbeat | `_on_peer_heartbeat` | Status transition |

---

## 5. Message sizes, data rates, and bandwidth

### 5.1 Measurement method

Serialized sizes are **ROS 2 CDR payload** lengths produced by `rclpy.serialization.serialize_message(...)` on a built workspace (`swarm_interfaces` humble). Typical string values: `robot_id=ugv_01`, `session_id=a1b2c3d4e5f6` (12 hex), empty `frame_id`.  

**Note:** DDS/Zenoh may add **additional framing bytes** per vendor; totals below are **application message size × rate**. Multiply by middleware overhead factor (often ~1.0–1.1 for budgeting) when required.

### 5.2 Measured serialized sizes (bytes)

| Message | Representative content | Size (bytes) |
|---------|-------------------------|--------------|
| `Heartbeat` | As in §5.1 | **51** |
| `UInt32` | `data=5` | **8** |
| `String` | `"JOINED ugv_02"` | **22** |
| `PeerTable` | owner `ugv_01`, **0 peers** | **36** |
| `PeerTable` | **1 peer** (`ugv_02` + session + status) | **66** |
| `PeerTable` | **5 peers** | **194** |
| `PeerTable` | **10 peers** | **354** |
| `NodeStatus` | Example with 3 KV pairs diagnostic fields | **218** |

### 5.3 Symbol definitions

Let:

- \(R\) = number of robots in the swarm (each runs both heartbeat nodes unless noted).
- Default: \(f_{\text{hb}} = 1/\texttt{heartbeat\_period\_sec} = 1\) Hz.
- Default: \(f_{\text{peers}} = 1/\texttt{peers\_publish\_period\_sec} = 2\) Hz.
- \(N = R - 1\) = number of **peer** robots tracked by each `peer_subscriber_node`.

### 5.4 Per-robot outbound (transmit) — `swarm_heartbeat` related

**heartbeat_publisher only**

| Stream | Approx. bytes/msg | Rate | Data rate |
|--------|-------------------|------|-----------|
| `Heartbeat` | 51 | \(f_{\text{hb}}\) | \(51 f_{\text{hb}}\) B/s |
| `NodeStatus` | 218 | 1 Hz | 218 B/s |

**publisher subtotal** (defaults): \(51 + 218 = 269\) **B/s** ≈ **2.15 kb/s**.

**peer_subscriber only** (sizes scale with \(N\); use §5.2 lookup or interpolate)

| Stream | Approx. bytes/msg | Rate | Data rate |
|--------|-------------------|------|-----------|
| `PeerTable` | \(S_{\text{PT}}(N)\) | \(f_{\text{peers}}\) | \(f_{\text{peers}} \cdot S_{\text{PT}}(N)\) |
| `UInt32` | 8 | \(f_{\text{peers}}\) | \(8 f_{\text{peers}}\) |
| `String` events | ~22 (variable) | rare | ≈ 0 B/s averaged |
| `NodeStatus` | 218 | 1 Hz | 218 B/s |

**subscriber subtotal defaults** (\(f_{\text{peers}}=2\), illustrative \(N\) from table):

| \(N\) peers | \(S_{\text{PT}}(N)\) (measured) | PeerTable + UInt32 contrib. | + NodeStatus |
|-------------|---------------------------------|--------------------------------|---------------|
| 1 | 66 | 2×(66+8) = **148** B/s | +218 ⇒ **366** B/s |
| 5 | 194 | 2×(194+8) = **404** B/s | +218 ⇒ **622** B/s |
| 10 | 354 | 2×(354+8) = **724** B/s | +218 ⇒ **942** B/s |

**Combined per robot** (both nodes): sum publisher subtotal + subscriber subtotal ≈ \(269 + 366 = 635\) **B/s** for **R=2** (\(N=1\)).

Convert: **bytes/s × 8 = bits/s**.

### 5.5 Per-robot inbound (receive) — peer subscriber

Each peer publishes one `Heartbeat` stream at ~~\(f_{\text{hb}}\) Hz per remote robot:

| Source | Streams | Approx. inbound data rate |
|--------|---------|---------------------------|
| From other robots | \(N\) × `Heartbeat` | \(N \cdot 51 \cdot f_{\text{hb}}\) B/s |

**Example:** \(R=10\), \(N=9\), \(f_{\text{hb}}=1\) ⇒ **459 B/s** inbound heartbeats **only**.

Discovery calls `get_topic_names_and_types()` at `heartbeat_discovery_period_sec`; overhead is implementation-dependent and typically small versus continuous streams.

### 5.6 Swarm-level order-of-magnitude (full mesh intuition)

Under a model where **each** robot runs both nodes:

- Aggregate **heartbeat** publishers: \(R\) topics each at \(\sim\)51 B × 1 Hz.
- Aggregate **heartbeat** receptions: \(R\) subscribers each pulls \(R-1\) streams → \(R(R-1) \cdot 51\) B/s **if** counted as edge copies across the fleet (physical links depend on Zenoh/DDS topology — may be optimized).

For \(R=10\):

- serialized heartbeat churn \(\sim\) \(10 × 51 +\) subscription side \(\sim\) \(10×9×51\) … use only with explicit network model.

---

## 6. Test status

| Category | Status |
|----------|--------|
| Automated unit/integration tests in `swarm_heartbeat` | **Not present** in package |
| Serialization sizes | **Measured** on 2026-04-28 (this report) |

**Suggested manual checks:** echo heartbeat topic; launch two namespaces; verify `PeerTable` and timeout `DEAD`.

---

## 7. Dependencies

**Runtime:** `rclpy`, `std_msgs`, `swarm_interfaces`, `swarm_common`.  
**Integration:** launched from `swarm_bringup` `swarm_robot.launch.py` with shared `robot_id` and `swarm_robot_ids`.

---

## 8. References (code paths)

| Component | Path |
|-----------|------|
| Publisher | `swarm_heartbeat/heartbeat_publisher_node.py` |
| Peer subscriber | `swarm_heartbeat/peer_subscriber_node.py` |
| Interfaces | `swarm_interfaces/msg/Heartbeat.msg`, `PeerTable.msg`, `PeerInfo.msg` |

---

*End of VLINT submission document.*

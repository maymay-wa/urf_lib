#include <stdint.h>

#define PDU_FLAGS 0x01
#define PDU_PARTIAL_UUID16 0x02
#define PDU_ALL_UUID16 0x03
#define PDU_PARTIAL_UUID32 0x04
#define PDU_ALL_UUID32 0x05
#define PDU_PARTIAL_UUID128 0x06
#define PDU_ALL_UUID128 0x07
#define PDU_SHORT_NAME 0x08
#define PDU_LONG_NAME 0x09
#define PDU_ADV_INTERVAL 0x1A
#define PDU_MANUFACTURER_SPEC 0xFF

enum
{
	ble_mode_off = 0,
	ble_mode_advertising,
	ble_mode_connection,
	ble_mode_error
};

enum
{
	ble_adv_idle = 0,
	ble_adv_sent,
	ble_adv_scan_request,
	ble_adv_scan_response,
	ble_adv_conn_request,
	ble_adv_conn_ready
};

enum
{
	ble_conn_off = 0,
	ble_conn_init,
	ble_conn_wait,
	ble_conn_ok,
	ble_conn_timeout
};

enum
{
	ble_radio_off = 0,
	ble_radio_rx = 0x01,
	ble_radio_tx = 0x02
};

typedef struct {
    union {
        uint8_t value;
        struct {
			unsigned limited_discovery : 1;
			unsigned general_discovery : 1;
			unsigned BREDR_not_supported : 1;
			unsigned controller_BLE_BREDR : 1;
			unsigned host_BLE_BREDR : 1;
			unsigned : 3;
        }f;
    };
} sBLE_flags;



void ble_init_radio();
void ble_set_our_mac(uint8_t *mac);
//void ble_set_advertiser_channel(uint8_t channel_num); //255 - auto circle
//void ble_send_advertisement(uint8_t *payload, int length);
void ble_radio_irq();

void ble_set_connection_mode(int is_connectable);
int ble_channel_to_frequency(int channel);

void ble_send_advertisement_packet(int pdu_length, uint8_t *pdu, int ble_channel);
void ble_LL_send_PDU(uint32_t addr, int pdu_length, uint8_t *pdu, int ble_channel);
void ble_LL_respond_PDU(uint32_t addr, int pdu_length, uint8_t *pdu, int ble_channel);

int ble_add_field_to_pdu(uint8_t *pdu, int pdu_len, uint8_t *data, int data_len, uint8_t data_type);
int ble_prepare_adv_pdu(uint8_t *pdu, int payload_len, uint8_t *payload, uint8_t type, uint8_t rand_rx, uint8_t rand_tx);
int ble_prepare_data_pdu(uint8_t *pdu, int payload_len, uint8_t *payload, uint8_t ll_data_header1);

uint32_t ble_get_last_rx_id();
int ble_get_last_rx_pack(uint8_t *buf, int max_buf_len);
int ble_get_last_rx_pack_crc();

void *ble_get_ll_link();
int ble_get_conn_state();

int ble_get_current_MTU();

// AD structures sent in SCAN_RSP after our address (max 31 bytes). len 0 = address only.
void ble_set_scan_response_data(const uint8_t *data, int len);

// --- Available with URF_BLE_LL_STRICT_ACK=1 (the calls are harmless no-ops otherwise) ---
// Ask the central for a Data Length Update (LL_LENGTH_REQ), once per connection.
void ble_request_data_length(void);
// Send an L2CAP LE Connection Parameter Update Request. Units: interval 1.25 ms,
// latency in connection events, timeout 10 ms. Returns 0 if queued.
int ble_request_conn_params(uint16_t interval_min, uint16_t interval_max, uint16_t latency, uint16_t timeout);
// -1 no answer yet, 0 accepted, 1 rejected, 2 central did not understand the command
int ble_get_conn_param_result(void);
// Current connection interval (1.25 ms units), 0 when not connected
uint16_t ble_get_conn_interval(void);
// Largest LL payload we may send right now: min(our max, what the central can receive)
int ble_get_max_tx_payload(void);
// Longest time (us) from RX END interrupt entry to the reply being in place. The radio starts
// transmitting ~140 us after RX END, so this must stay well under that. 0 without strict mode.
uint32_t ble_get_tx_setup_max_us(void);
// Call right before something that halts the CPU (and every interrupt) for up to `us`: a flash
// write or page erase. 1 = go ahead now: connected and between connection events with enough
// time before the next one, or advertising (the listen window is closed; a scanner just retries),
// or the radio isn't in BLE use. 0 = not now, ask again on a later main-loop pass.
int ble_prepare_cpu_stall(uint32_t us);

void ble_peripheral_set_ER(uint8_t *er_text);
void ble_peripheral_set_IR(uint8_t *ir_text);
void ble_peripheral_generate_keys();

void ble_peripheral_generate_mac(uint8_t *res);
int ble_peripheral_in_pairing();

uint32_t ble_get_hop_time_mcs();

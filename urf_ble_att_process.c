#include "urf_ble_att_process.h"
#define MAX_SERVICE_COUNT 16
#define MAX_CHARACTERISTICS_COUNT 64

sService* all_services_idx[MAX_SERVICE_COUNT];
sCharacteristic *all_characteristics_idx[MAX_CHARACTERISTICS_COUNT];
int service_count = 0;
int characteristics_count = 0;

uint16_t ble_our_max_mtu = 37; //default, before LL length update

void ble_update_our_mtu(int size)
{
	if(size < 37) ble_our_max_mtu = 37;
	else if(size > URF_BLE_ATT_MAX_MTU) ble_our_max_mtu = URF_BLE_ATT_MAX_MTU;
	else ble_our_max_mtu = size;
}

int ble_add_service(sService* srv)
{
	if(service_count >= MAX_SERVICE_COUNT) return -1;
	srv->mem_idx = service_count;
	all_services_idx[service_count++] = srv;
	return service_count;
}

int ble_add_characteristic(sCharacteristic* chr)
{
	if(characteristics_count >= MAX_CHARACTERISTICS_COUNT) return -1;
	chr->mem_idx = characteristics_count;
	all_characteristics_idx[characteristics_count++] = chr;
	return characteristics_count;
}

void ble_uuid_from_text(uint8_t* uuid, char *uuid_str)
{
	//03B80E5A EDE84B33 A7516CE3 4EC4C700
//	MIDI_service.uuid_128[0] = 0x4EC4C700;
//	MIDI_service.uuid_128[1] = 0xA7516CE3;
//	MIDI_service.uuid_128[2] = 0xEDE84B33;
//	MIDI_service.uuid_128[3] = 0x03B80E5A;
//UUID: 03B80E5A-EDE8-4B33-A751-6CE34EC4C700

	int spos = 0;
	while(uuid_str[spos]) spos++;
	spos--;
	for(int x = 0; x < 16; x++)
	{
		int lL = -1, lU = -1;
		while(1)
		{
			lL = uuid_str[spos];
			spos--;
			if(lL >= '0' && lL <= '9') break;
			if(lL >= 'a' && lL <= 'f') break;
			if(lL >= 'A' && lL <= 'F') break;
			if(spos < 1) break;
		}
		while(1)
		{
			lU = uuid_str[spos];
			spos--;
			if(lU >= '0' && lU <= '9') break;
			if(lU >= 'a' && lU <= 'f') break;
			if(lU >= 'A' && lU <= 'F') break;
			if(spos < 0) break;
		}
		int vU = 0, vL = 0;
		if(lU >= '0' && lU <= '9') vU = lU-'0';
		if(lU >= 'a' && lU <= 'f') vU = 10 + lU-'a';
		if(lU >= 'A' && lU <= 'F') vU = 10 + lU-'A';
		if(lL >= '0' && lL <= '9') vL = lL-'0';
		if(lL >= 'a' && lL <= 'f') vL = 10 + lL-'a';
		if(lL >= 'A' && lL <= 'F') vL = 10 + lL-'A';
		uuid[x] = vU*16 + vL;
	}
}

void ble_ATT_error_respond(uint8_t failed_opcode, uint16_t failed_attribute, uint8_t error_code, sATT_link *att_link)
{
	att_link->response_buf[0] = ATT_ERROR_RSP;
	att_link->response_buf[1] = failed_opcode;
	att_link->response_buf[2] = failed_attribute;
	att_link->response_buf[3] = failed_attribute>>8;
	att_link->response_buf[4] = error_code;

	att_link->response_pending = 1;
	att_link->response_length = 5;

#ifdef BLE_DEBUG_PRINTS
	uprintf("ATT ERR %02X %d %02X\n", failed_opcode, failed_attribute, error_code);
#endif
}

int fill_characteristics_value_to_buf(sCharacteristic *chr, uint8_t *buf)
{
	int pos = 0;
	for(int x = 0; x < chr->val_length; x++)
		buf[pos++] = chr->value[x];
	return pos;
}

// Copies at most max_len bytes of the value starting at offset; returns bytes copied.
static int att_copy_value(sCharacteristic *chr, int offset, uint8_t *buf, int max_len)
{
	int len = chr->val_length - offset;
	if(len > max_len) len = max_len;
	if(len < 0) len = 0;
	for(int x = 0; x < len; x++)
		buf[x] = chr->value[offset + x];
	return len;
}

// Requests (as opposed to commands, responses, notifications, indications and confirmations)
// must always get an answer, otherwise the client hits the 30 s ATT transaction timeout
// and the bearer becomes unusable. Responses, NTF (0x1B), IND (0x1D) and multi-NTF (0x23)
// have odd opcodes; commands have bit 6 set; 0x1E is the indication confirmation.
static int att_is_request(uint8_t opcode)
{
	if(opcode & 0x40) return 0;
	if(opcode & 0x01) return 0;
	if(opcode == ATT_HANDLE_VALUE_CFM) return 0;
	return 1;
}

// Attribute type stored at a handle. Returns 1 if an attribute exists there, with either
// *uuid16 set (16-bit type) or *uuid16 == 0 and *uuid128 pointing to the 128-bit type.
static int att_type_at_handle(uint16_t h, uint16_t *uuid16, uint8_t **uuid128)
{
	for(int s = 0; s < service_count; s++)
		if(all_services_idx[s]->handle == h)
		{
			*uuid16 = (all_services_idx[s]->type == UUID_SECONDARY_SERVICE) ? UUID_SECONDARY_SERVICE : UUID_PRIMARY_SERVICE;
			return 1;
		}
	for(int c = 0; c < characteristics_count; c++)
	{
		sCharacteristic *chr = all_characteristics_idx[c];
		if(chr->handle == h)
		{
			*uuid16 = UUID_CHARACTERISTIC;
			return 1;
		}
		if(chr->value_handle == h)
		{
			*uuid16 = chr->uuid_16;
			*uuid128 = chr->uuid_128;
			return 1;
		}
		for(int d = 0; d < chr->descriptor_count; d++)
			if(chr->descriptor_handles[d] == h)
			{
				*uuid16 = chr->descriptor_uuids[d];
				return 1;
			}
	}
	return 0;
}

static uint16_t att_max_handle(void)
{
	uint16_t mh = 0;
	for(int s = 0; s < service_count; s++)
		if(all_services_idx[s]->handle > mh) mh = all_services_idx[s]->handle;
	for(int c = 0; c < characteristics_count; c++)
	{
		sCharacteristic *chr = all_characteristics_idx[c];
		if(chr->value_handle > mh) mh = chr->value_handle;
		for(int d = 0; d < chr->descriptor_count; d++)
			if(chr->descriptor_handles[d] > mh) mh = chr->descriptor_handles[d];
	}
	return mh;
}

// 16-bit UUID xxxx expanded with the Bluetooth base UUID, little-endian
static int att_uuid128_is_uuid16(volatile uint8_t *u128, uint16_t u16)
{
	static const uint8_t base[16] = {0xFB,0x34,0x9B,0x5F,0x80,0x00,0x00,0x80,0x00,0x10,0x00,0x00,0,0,0x00,0x00};
	for(int n = 0; n < 16; n++)
	{
		if(n == 12) { if(u128[n] != (u16 & 0xFF)) return 0; continue; }
		if(n == 13) { if(u128[n] != (u16 >> 8)) return 0; continue; }
		if(u128[n] != base[n]) return 0;
	}
	return 1;
}

// Value of a service or characteristic declaration at handle h (readable per the GATT spec).
// Returns its length, or -1 if h is not a declaration.
static int att_declaration_value(uint16_t h, uint8_t *out)
{
	for(int s = 0; s < service_count; s++)
		if(all_services_idx[s]->handle == h)
		{
			sService *srv = all_services_idx[s];
			if(srv->uuid_16 > 0)
			{
				out[0] = srv->uuid_16;
				out[1] = srv->uuid_16>>8;
				return 2;
			}
			for(int x = 0; x < 16; x++)
				out[x] = srv->uuid_128[x];
			return 16;
		}
	for(int c = 0; c < characteristics_count; c++)
	{
		sCharacteristic *chr = all_characteristics_idx[c];
		if(chr->handle != h) continue;
		out[0] = chr->properties;
		out[1] = chr->value_handle;
		out[2] = chr->value_handle>>8;
		if(chr->uuid_16 > 0)
		{
			out[3] = chr->uuid_16;
			out[4] = chr->uuid_16>>8;
			return 5;
		}
		for(int x = 0; x < 16; x++)
			out[3+x] = chr->uuid_128[x];
		return 19;
	}
	return -1;
}

// Finds the characteristic owning a value or descriptor handle. Returns NULL if none;
// *descr is set to the descriptor index or -1 for the value itself.
static sCharacteristic *att_find_by_handle(uint16_t handle, int *descr)
{
	*descr = -1;
	for(int c = 0; c < characteristics_count; c++)
	{
		sCharacteristic *chr = all_characteristics_idx[c];
		if(handle == chr->value_handle)
			return chr;
		for(int d = 0; d < chr->descriptor_count; d++)
			if(handle == chr->descriptor_handles[d])
			{
				*descr = d;
				return chr;
			}
	}
	return 0;
}

// PDU length check (ATT, Core Vol 3 Part F 3.4): a malformed request gets Invalid PDU,
// a malformed command is ignored. Never parse bytes the client did not send.
static int att_length_ok(uint8_t opcode, int length)
{
	switch(opcode)
	{
	case ATT_EXCHANGE_MTU_REQ: return length == 3;
	case ATT_FIND_INFORMATION_REQ: return length == 5;
	case ATT_FIND_BY_TYPE_VALUE_REQ: return length >= 7;
	case ATT_READ_BY_TYPE_REQ: return length == 7 || length == 21;
	case ATT_READ_REQ: return length == 3;
	case ATT_READ_BLOB_REQ: return length == 5;
	case ATT_READ_BY_GROUP_TYPE_REQ: return length == 7 || length == 21;
	case ATT_WRITE_REQ: return length >= 3;
	case ATT_WRITE_CMD: return length >= 3;
	default: return length >= 1;
	}
}

void ble_process_ATT(int length, volatile uint8_t *pdu, sATT_link *att_link)
{
	uint8_t opcode = pdu[0];
	int handled = 0;
	if(length < 1) return;
	if(!att_length_ok(opcode, length))
	{
		if(att_is_request(opcode))
			ble_ATT_error_respond(opcode, 0, ATT_ERROR_INVALID_PDU, att_link);
		return;
	}
	if(opcode == ATT_EXCHANGE_MTU_REQ)
	{
		handled = 1;
		uint16_t mtu = pdu[1] | (pdu[2]<<8);
#ifdef BLE_DEBUG_PRINTS
		uprintf("MTU EXCH REQ %d\n", mtu);
#endif

		if(mtu >= ATT_MTU_DEFAULT)
		{
			att_link->response_buf[0] = ATT_EXCHANGE_MTU_RSP;
			att_link->response_buf[1] = ble_our_max_mtu;
			att_link->response_buf[2] = ble_our_max_mtu>>8;
			att_link->response_pending = 1;
			att_link->response_length = 3;
			att_link->mtu_change_pending = mtu;
			if(ble_our_max_mtu < mtu)
				att_link->mtu_change_pending = ble_our_max_mtu;
			// The client sends nothing else until it has our response, and the response is queued
			// ahead of any notification, so the new MTU can take effect right away.
			att_link->mtu = att_link->mtu_change_pending;
			if(att_link->mtu < ATT_MTU_DEFAULT) att_link->mtu = ATT_MTU_DEFAULT;
		}
		else
		{
			ble_ATT_error_respond(ATT_EXCHANGE_MTU_REQ, 0, ATT_ERROR_INVALID_PDU, att_link);
		}
		goto BLE_ATT_PROCESSING_END;
	}
	if(opcode == ATT_FIND_INFORMATION_REQ) //descriptor discovery / attribute enumeration
	{
		handled = 1;
		uint16_t start_handle = pdu[1] | (pdu[2]<<8);
		uint16_t end_handle = pdu[3] | (pdu[4]<<8);
		if(start_handle > end_handle || start_handle == 0)
		{
			ble_ATT_error_respond(ATT_FIND_INFORMATION_REQ, start_handle, ATT_ERROR_INVALID_HANDLE, att_link);
			goto BLE_ATT_PROCESSING_END;
		}
		uint16_t max_h = att_max_handle();
		if(end_handle > max_h) end_handle = max_h;

		att_link->response_buf[0] = ATT_FIND_INFORMATION_RSP;
		int pos = 1;
		int format = 0; //1: 16-bit UUIDs, 2: 128-bit UUIDs - one format per response
		for(uint32_t h = start_handle; h <= end_handle; h++)
		{
			uint16_t u16 = 0;
			uint8_t *u128 = 0;
			if(!att_type_at_handle(h, &u16, &u128)) continue;
			int f = (u16 > 0) ? 1 : 2;
			int entry_len = (f == 1) ? 4 : 18;
			if(format == 0)
			{
				format = f;
				att_link->response_buf[pos++] = f;
			}
			else if(f != format) break;
			if(pos + entry_len > att_link->mtu) break;
			att_link->response_buf[pos++] = h;
			att_link->response_buf[pos++] = h>>8;
			if(f == 1)
			{
				att_link->response_buf[pos++] = u16;
				att_link->response_buf[pos++] = u16>>8;
			}
			else
			{
				for(int x = 0; x < 16; x++)
					att_link->response_buf[pos++] = u128[x];
			}
		}
		if(format == 0)
			ble_ATT_error_respond(ATT_FIND_INFORMATION_REQ, start_handle, ATT_ERROR_ATTRIBUTE_NOT_FOUND, att_link);
		else
		{
			att_link->response_pending = 1;
			att_link->response_length = pos;
#ifdef BLE_DEBUG_PRINTS
			uprintf("ATT FIND INFO %d\n", start_handle);
#endif
		}
		goto BLE_ATT_PROCESSING_END;
	}
	if(opcode == ATT_FIND_BY_TYPE_VALUE_REQ) //primary service discovery by service UUID
	{
		handled = 1;
		uint16_t start_handle = pdu[1] | (pdu[2]<<8);
		uint16_t end_handle = pdu[3] | (pdu[4]<<8);
		uint16_t attr_type = pdu[5] | (pdu[6]<<8);
		int value_len = length - 7;
		if(start_handle > end_handle || start_handle == 0)
		{
			ble_ATT_error_respond(ATT_FIND_BY_TYPE_VALUE_REQ, start_handle, ATT_ERROR_INVALID_HANDLE, att_link);
			goto BLE_ATT_PROCESSING_END;
		}
		att_link->response_buf[0] = ATT_FIND_BY_TYPE_VALUE_RSP;
		int pos = 1;
		if(attr_type == UUID_PRIMARY_SERVICE && (value_len == 2 || value_len == 16))
		{
			volatile uint8_t *val = pdu + 7;
			for(int s = 0; s < service_count; s++)
			{
				sService *srv = all_services_idx[s];
				if(srv->type == UUID_SECONDARY_SERVICE) continue;
				if(srv->handle < start_handle || srv->handle > end_handle) continue;
				int match = 0;
				if(srv->uuid_16 > 0)
				{
					if(value_len == 2) match = ((val[0] | (val[1]<<8)) == srv->uuid_16);
					else match = att_uuid128_is_uuid16(val, srv->uuid_16);
				}
				else if(value_len == 16)
				{
					match = 1;
					for(int n = 0; n < 16; n++)
						if(val[n] != srv->uuid_128[n]) { match = 0; break; }
				}
				if(!match) continue;
				if(pos + 4 > att_link->mtu) break;
				att_link->response_buf[pos++] = srv->handle;
				att_link->response_buf[pos++] = srv->handle>>8;
				att_link->response_buf[pos++] = srv->group_end;
				att_link->response_buf[pos++] = srv->group_end>>8;
			}
		}
		if(pos < 5)
			ble_ATT_error_respond(ATT_FIND_BY_TYPE_VALUE_REQ, start_handle, ATT_ERROR_ATTRIBUTE_NOT_FOUND, att_link);
		else
		{
			att_link->response_pending = 1;
			att_link->response_length = pos;
		}
		goto BLE_ATT_PROCESSING_END;
	}
	if(opcode == ATT_READ_BY_GROUP_TYPE_REQ) //service discovery
	{
		handled = 1;
		uint16_t start_handle = pdu[1] | (pdu[2]<<8);
		uint16_t end_handle = pdu[3] | (pdu[4]<<8);
		if(start_handle > end_handle || start_handle == 0)
		{
			ble_ATT_error_respond(ATT_READ_BY_GROUP_TYPE_REQ, start_handle, ATT_ERROR_INVALID_HANDLE, att_link);
			goto BLE_ATT_PROCESSING_END;
		}
		uint16_t group_type = pdu[5] | (pdu[6]<<8);
		att_link->response_buf[0] = ATT_READ_BY_GROUP_TYPE_RSP;
		if(group_type == UUID_PRIMARY_SERVICE && length == 7)
		{
			int pos = 1;
			int service_type_used = -1;
			for(int s = 0; s < service_count; s++)
			{
				if(all_services_idx[s]->handle >= start_handle && all_services_idx[s]->handle <= end_handle)
				{
					if(all_services_idx[s]->uuid_16 > 0 && service_type_used != 2)
					{
						if(pos + 6 > att_link->mtu) break;
						if(service_type_used < 0)
						{
							service_type_used = 1;
							att_link->response_buf[pos++] = 6;
						}
						att_link->response_buf[pos++] = all_services_idx[s]->handle;
						att_link->response_buf[pos++] = all_services_idx[s]->handle>>8;
						att_link->response_buf[pos++] = all_services_idx[s]->group_end;
						att_link->response_buf[pos++] = all_services_idx[s]->group_end>>8;
						att_link->response_buf[pos++] = all_services_idx[s]->uuid_16;
						att_link->response_buf[pos++] = all_services_idx[s]->uuid_16>>8;
					}
					else if(all_services_idx[s]->uuid_16 == 0 && service_type_used != 1)
					{
						if(pos + 20 > att_link->mtu) break;
						if(service_type_used < 0)
						{
							service_type_used = 2;
							att_link->response_buf[pos++] = 20;
						}
						att_link->response_buf[pos++] = all_services_idx[s]->handle;
						att_link->response_buf[pos++] = all_services_idx[s]->handle>>8;
						att_link->response_buf[pos++] = all_services_idx[s]->group_end;
						att_link->response_buf[pos++] = all_services_idx[s]->group_end>>8;
						for(int x = 0; x < 16; x++)
							att_link->response_buf[pos++] = all_services_idx[s]->uuid_128[x];
					}
					else break; //format changes: the client continues after the last returned group
				}
			}
			if(pos < 6) //no service fits criteria
			{
				ble_ATT_error_respond(ATT_READ_BY_GROUP_TYPE_REQ, start_handle, ATT_ERROR_ATTRIBUTE_NOT_FOUND, att_link);
			}
			else
			{
				att_link->response_pending = 1;
				att_link->response_length = pos;
#ifdef BLE_DEBUG_PRINTS
				uprintf("ATT PR SVC %d\n", start_handle);
#endif
			}
		}
		else if(group_type == UUID_SECONDARY_SERVICE && length == 7)
			ble_ATT_error_respond(ATT_READ_BY_GROUP_TYPE_REQ, start_handle, ATT_ERROR_ATTRIBUTE_NOT_FOUND, att_link);
		else
			ble_ATT_error_respond(ATT_READ_BY_GROUP_TYPE_REQ, start_handle, ATT_ERROR_UNSUPPORTED_GROUP_TYPE, att_link);

		goto BLE_ATT_PROCESSING_END;
	}
	if(opcode == ATT_READ_BY_TYPE_REQ) //service discovery or reading value by UUID
	{
		handled = 1;
		uint16_t start_handle = pdu[1] | (pdu[2]<<8);
		uint16_t end_handle = pdu[3] | (pdu[4]<<8);
		if(start_handle > end_handle || start_handle == 0)
		{
#ifdef BLE_DEBUG_PRINTS
			uprintf("ATT_READ_BY_TYPE handle err %d\n", start_handle);
#endif
			ble_ATT_error_respond(ATT_READ_BY_TYPE_REQ, start_handle, ATT_ERROR_INVALID_HANDLE, att_link);
			goto BLE_ATT_PROCESSING_END;
		}
		uint16_t type = pdu[5] | (pdu[6]<<8);
		uint8_t type_128[16];
		if(length > 16) //128-bit UUID
			for(int n = 0; n < 16; n++)
				type_128[n] = pdu[5+n];

		att_link->response_buf[0] = ATT_READ_BY_TYPE_RSP;

		if(length <= 16 && type == UUID_INCLUDE)
		{
#ifdef BLE_DEBUG_PRINTS
			uprintf("ATT_READ_BY_TYPE err include\n");
#endif
			ble_ATT_error_respond(ATT_READ_BY_TYPE_REQ, start_handle, ATT_ERROR_ATTRIBUTE_NOT_FOUND, att_link);
			goto BLE_ATT_PROCESSING_END;
		}

		if(length <= 16 && type == UUID_CHARACTERISTIC) //discovery
		{
			int pos = 1;
			for(int c = 0; c < characteristics_count; c++)
			{
				if(all_characteristics_idx[c]->handle >= start_handle && all_characteristics_idx[c]->handle <= end_handle)
				{
					if(all_characteristics_idx[c]->uuid_16 > 0)
						att_link->response_buf[pos++] = 2+3+2;
					else
						att_link->response_buf[pos++] = 2+3+16;
					att_link->response_buf[pos++] = all_characteristics_idx[c]->handle;
					att_link->response_buf[pos++] = all_characteristics_idx[c]->handle>>8;

					att_link->response_buf[pos++] = all_characteristics_idx[c]->properties;
					att_link->response_buf[pos++] = all_characteristics_idx[c]->value_handle;
					att_link->response_buf[pos++] = all_characteristics_idx[c]->value_handle>>8;
					if(all_characteristics_idx[c]->uuid_16 > 0)
					{
						att_link->response_buf[pos++] = all_characteristics_idx[c]->uuid_16;
						att_link->response_buf[pos++] = all_characteristics_idx[c]->uuid_16>>8;
					}
					else
					{
						for(int x = 0; x < 16; x++)
							att_link->response_buf[pos++] = all_characteristics_idx[c]->uuid_128[x];
					}
					break; //one per response, the client continues from the returned handle
				}
			}
			if(pos < 3) //no characteristics fits criteria
				ble_ATT_error_respond(ATT_READ_BY_TYPE_REQ, start_handle, ATT_ERROR_ATTRIBUTE_NOT_FOUND, att_link);
			else
			{
				att_link->response_pending = 1;
				att_link->response_length = pos;
			}

			goto BLE_ATT_PROCESSING_END;
		}
		else //reading by UUID
		{
			int pos = 1;
			for(int c = 0; c < characteristics_count; c++)
			{
				sCharacteristic *chr = all_characteristics_idx[c];
				if(chr->value_handle >= start_handle && chr->value_handle <= end_handle)
				{
					if(length > 16 && chr->uuid_16 > 0) continue;
					if(length <= 16 && chr->uuid_16 == 0) continue;
					if(length <= 16 && chr->uuid_16 != type) continue;
					if(length > 16)
					{
						int match = 1;
						for(int n = 0; n < 16; n++)
							if(type_128[n] != chr->uuid_128[n]) { match = 0; break; }
						if(!match) continue;
					}

					int max_len = att_link->mtu - 4; //opcode, length, handle
					if(max_len > 253) max_len = 253;
					pos = 2;
					att_link->response_buf[pos++] = chr->value_handle;
					att_link->response_buf[pos++] = chr->value_handle>>8;
					int vlen = att_copy_value(chr, 0, att_link->response_buf + pos, max_len);
					pos += vlen;
					att_link->response_buf[1] = 2 + vlen;
					chr->had_read = 1;
					break;
				}
			}
			if(pos < 3) //no characteristics fits criteria
				ble_ATT_error_respond(ATT_READ_BY_TYPE_REQ, start_handle, ATT_ERROR_ATTRIBUTE_NOT_FOUND, att_link);
			else
			{
				att_link->response_pending = 1;
				att_link->response_length = pos;
#ifdef BLE_DEBUG_PRINTS
				uprintf("ATT CHR %d\n", start_handle);
#endif
			}
			goto BLE_ATT_PROCESSING_END;
		}
	}
	if(opcode == ATT_READ_REQ || opcode == ATT_READ_BLOB_REQ) //simple read / long read continuation
	{
		handled = 1;
		uint16_t handle = pdu[1] | (pdu[2]<<8);
		int offset = 0;
		if(opcode == ATT_READ_BLOB_REQ)
			offset = pdu[3] | (pdu[4]<<8);
#ifdef BLE_DEBUG_PRINTS
		uprintf("ATT READ %d +%d\n", handle, offset);
#endif
		int read_descr;
		sCharacteristic *chr = att_find_by_handle(handle, &read_descr);
		if(!chr)
		{
			uint8_t decl[19];
			int dlen = att_declaration_value(handle, decl);
			if(dlen < 0)
			{
				ble_ATT_error_respond(opcode, handle, ATT_ERROR_INVALID_HANDLE, att_link);
				goto BLE_ATT_PROCESSING_END;
			}
			if(offset > dlen)
			{
				ble_ATT_error_respond(opcode, handle, ATT_ERROR_INVALID_OFFSET, att_link);
				goto BLE_ATT_PROCESSING_END;
			}
			att_link->response_buf[0] = (opcode == ATT_READ_REQ) ? ATT_READ_RSP : ATT_READ_BLOB_RSP;
			int n = dlen - offset;
			if(n > att_link->mtu - 1) n = att_link->mtu - 1;
			for(int x = 0; x < n; x++)
				att_link->response_buf[1+x] = decl[offset+x];
			att_link->response_pending = 1;
			att_link->response_length = 1 + n;
			goto BLE_ATT_PROCESSING_END;
		}
		att_link->response_buf[0] = (opcode == ATT_READ_REQ) ? ATT_READ_RSP : ATT_READ_BLOB_RSP;
		int pos = 1;
		int max_len = att_link->mtu - 1;
		if(read_descr < 0)
		{
			if(offset > chr->val_length)
			{
				ble_ATT_error_respond(opcode, handle, ATT_ERROR_INVALID_OFFSET, att_link);
				goto BLE_ATT_PROCESSING_END;
			}
			pos += att_copy_value(chr, offset, att_link->response_buf+1, max_len);
			chr->had_read = 1;
		}
		else
		{
			uint8_t dv[2];
			dv[0] = chr->descriptor_values[read_descr];
			dv[1] = chr->descriptor_values[read_descr]>>8;
			if(offset > 2)
			{
				ble_ATT_error_respond(opcode, handle, ATT_ERROR_INVALID_OFFSET, att_link);
				goto BLE_ATT_PROCESSING_END;
			}
			for(int x = offset; x < 2; x++)
				att_link->response_buf[pos++] = dv[x];
		}

		att_link->response_pending = 1;
		att_link->response_length = pos;

		goto BLE_ATT_PROCESSING_END;
	}
	if(opcode == ATT_WRITE_REQ || opcode == ATT_WRITE_CMD) //simple write, with or without response
	{
		handled = 1;
		int is_cmd = (opcode == ATT_WRITE_CMD);
		uint16_t handle = pdu[1] | (pdu[2]<<8);
#ifdef BLE_DEBUG_PRINTS
		uprintf("ATT WRITE%s %d\n", is_cmd?" CMD":"", handle);
#endif
		int read_descr;
		sCharacteristic *chr = att_find_by_handle(handle, &read_descr);
		if(!chr)
		{
#ifdef BLE_DEBUG_PRINTS
			uprintf("ATT WRITE: handle not found\n");
#endif
			//no response is needed for a command, either for error or success.
			//Do not touch att_link->response_pending here: a command may arrive while the
			//response to an earlier request is still queued.
			uint8_t decl[19];
			if(!is_cmd)
				ble_ATT_error_respond(ATT_WRITE_REQ, handle,
					att_declaration_value(handle, decl) >= 0 ? ATT_ERROR_WRITE_NOT_PERMITTED : ATT_ERROR_INVALID_HANDLE, att_link);
			goto BLE_ATT_PROCESSING_END;
		}

		if(read_descr < 0)
		{
			int val_len = length - 3;
			if(val_len > 24) val_len = 24;
			if(val_len > URF_BLE_MAX_VALUE_LEN) val_len = URF_BLE_MAX_VALUE_LEN;
			if(val_len < 0) val_len = 0;
			for(int x = 0; x < val_len; x++)
			{
				chr->value[x] = pdu[3+x];
				chr->value_write_cache[x] = pdu[3+x];
			}
			chr->val_length = val_len;
			chr->val_cached_length = val_len;
			chr->had_write = 1;
#ifdef BLE_DEBUG_PRINTS
			uprintf("ATT WRITE: filled len %d\n", val_len);
#endif
		}
		else
		{
			chr->descriptor_values[read_descr] = pdu[3] | (pdu[4]<<8);
		}

		if(!is_cmd)
		{
			att_link->response_buf[0] = ATT_WRITE_RSP;
			att_link->response_pending = 1;
			att_link->response_length = 1;
		}

		goto BLE_ATT_PROCESSING_END;
	}

BLE_ATT_PROCESSING_END:
	if(!handled && att_is_request(opcode))
		ble_ATT_error_respond(opcode, 0, ATT_ERROR_NOT_SUPPORTED, att_link);
	return;
}
//New connection: CCCDs of a non-bonded client start at 0, and notifications still pending
//from the previous connection must not be sent to the new client.
void ble_clear_notifications(sATT_link *att_link)
{
	for(int c = 0; c < characteristics_count; c++)
	{
		sCharacteristic *chr = all_characteristics_idx[c];
		chr->changed = 0;
		if(chr->descriptor_count > 0)
			for(int d = 0; d < chr->descriptor_count; d++)
				if(chr->descriptor_uuids[d] == 0x2902)
					chr->descriptor_values[d] = 0;
	}
}
int ble_check_notifications(sATT_link *att_link) //check if any characteristics changed and send notification if required
{
	int had_change = 0;
	for(int c = 0; c < characteristics_count; c++)
	{
		if(all_characteristics_idx[c]->changed)
		{
			sCharacteristic *chr = all_characteristics_idx[c];
			att_link->response_buf[0] = ATT_HANDLE_VALUE_NTF;
			att_link->response_buf[1] = chr->value_handle;
			att_link->response_buf[2] = chr->value_handle>>8;
			int pos = 3;
			pos += fill_characteristics_value_to_buf(chr, att_link->response_buf+3);

			att_link->response_pending = 1;
			att_link->response_length = pos;
			chr->changed = 0;
			had_change = 1;
			break;
		}
	}
	return had_change;
}
//Notifications are only allowed while the client has the CCCD notification bit set
static int att_notify_enabled(sCharacteristic *chr)
{
	for(int d = 0; d < chr->descriptor_count; d++)
		if(chr->descriptor_uuids[d] == 0x2902)
			return chr->descriptor_values[d] & 1;
	return 0;
}
static sCharacteristic *att_next_notification(void)
{
	for(int c = 0; c < characteristics_count; c++)
	{
		sCharacteristic *chr = all_characteristics_idx[c];
		if(!chr->changed) continue;
		if(att_notify_enabled(chr)) return chr;
		chr->changed = 0; //not subscribed: drop it
	}
	return 0;
}
int ble_att_notification_len(int mtu)
{
	sCharacteristic *chr = att_next_notification();
	if(!chr) return 0;
	int len = chr->val_length;
	if(len > URF_BLE_MAX_VALUE_LEN) len = URF_BLE_MAX_VALUE_LEN;
	if(len > mtu - 3) len = mtu - 3;
	if(len < 0) len = 0;
	return 3 + len;
}
int ble_att_build_notification(volatile uint8_t *dst, int mtu)
{
	sCharacteristic *chr = att_next_notification();
	if(!chr) return 0;
	int len = ble_att_notification_len(mtu) - 3;
	dst[0] = ATT_HANDLE_VALUE_NTF;
	dst[1] = chr->value_handle;
	dst[2] = chr->value_handle>>8;
	for(int x = 0; x < len; x++)
		dst[3+x] = chr->value[x];
	chr->changed = 0;
	return 3 + len;
}
//check if for any scheduled ATT transactions
int ble_check_ATT(sATT_link *att_link)
{
	//for now, only notifications are implemented
	return ble_check_notifications(att_link);
}

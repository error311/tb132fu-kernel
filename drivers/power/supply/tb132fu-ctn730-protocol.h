/* SPDX-License-Identifier: GPL-2.0 */
#ifndef TB132FU_CTN730_PROTOCOL_H
#define TB132FU_CTN730_PROTOCOL_H

#include <linux/types.h>
#include <linux/errno.h>
#include <linux/string.h>

/* Wire commands/events and the MAC/RF inverse follow the fitted K52 driver.
 * Keep asynchronous presence/charging observations separate from host phase.
 */
enum ctn730_phase {
	CTN_WAIT_NORMAL, CTN_REQUEST_NORMAL, CTN_ENABLE, CTN_IDLE,
	CTN_DISABLE, CTN_RF_ON, CTN_MAC, CTN_RF_OFF, CTN_REPORT,
	CTN_APP_ENABLE, CTN_APP_CONNECT, CTN_APP_SEND, CTN_APP_REPLY,
	CTN_APP_DISABLE, CTN_STOPPED, CTN_FAULT,
};

struct ctn730_protocol {
	enum ctn730_phase phase;
	int pending;
	bool firmware_ready, requested_normal;
	bool attached, normal_device, uid_valid, have_mac, mac_attempted;
	bool disable_ack, disable_event;
	bool report_target, report_active, report_requested, report_known;
	bool app_pending, app_connected, app_received, app_success, app_result;
	u8 firmware[2], uid[7], mac[6], param[32], param_len;
	u8 firmware_status, last_charge_event, last_device_event;
	int charge_state, level, mac_error, app_error;
	u64 rf_ready_ms, messages, ignored, invalid_levels;
	u64 report_cancellations;
};

struct ctn730_command {
	u8 opcode, count, data[34];
};

static void ctn730_protocol_init(struct ctn730_protocol *s)
{
	memset(s, 0, sizeof(*s));
	s->phase = CTN_WAIT_NORMAL;
	s->pending = -1;
	s->level = -1;
	s->report_target = true;
}

static bool ctn730_protocol_busy(const struct ctn730_protocol *s)
{
	return s->pending >= 0 || (s->phase != CTN_IDLE &&
		s->phase != CTN_STOPPED && s->phase != CTN_FAULT);
}

/* K52 enables INFO only for a normal, identified, actively charging pen.
 * Full/absent pens do not require an invented INFO-OFF acknowledgement.
 */
static bool ctn730_protocol_report_applicable(const struct ctn730_protocol *s)
{
	return s->attached && s->normal_device && s->have_mac &&
		s->charge_state == 1;
}

static bool ctn730_protocol_report_parked(const struct ctn730_protocol *s)
{
	return !s->report_active &&
		(s->report_known || !ctn730_protocol_report_applicable(s));
}

static void ctn730_protocol_end_reports(struct ctn730_protocol *s)
{
	/* A real device-loss/replacement event ends this telemetry session.
	 * It is cancellation, not an ACK or proof of a programmed OFF value.
	 * Late report replies are ignored by the existing pending-op matcher.
	 */
	if (s->phase == CTN_REPORT && s->pending == 7) {
		s->pending = -1;
		s->phase = CTN_IDLE;
		s->report_cancellations++;
	}
	s->report_active = false;
	s->report_known = false;
}

/* Return one complete command, or a bounded delay/no work. No speculative
 * second command can overwrite an unconsumed response. PM allows only INFO.
 */
static int ctn730_protocol_next(struct ctn730_protocol *s, u64 now_ms,
		bool allow_session, struct ctn730_command *cmd, unsigned int *delay)
{
	*delay = 0;
	memset(cmd, 0, sizeof(*cmd));
	if (s->pending >= 0)
		return 0;
again:
	switch (s->phase) {
	case CTN_REQUEST_NORMAL:
		cmd->opcode = 0; cmd->count = 1; cmd->data[0] = 0;
		s->requested_normal = true; s->phase = CTN_WAIT_NORMAL;
		break;
	case CTN_ENABLE:
		cmd->opcode = 0x10; cmd->count = 2;
		cmd->data[0] = 0xf4; cmd->data[1] = 1; /* K52:500ms detector. */
		break;
	case CTN_IDLE:
		if (allow_session && s->attached && s->normal_device &&
		    !s->have_mac && !s->mac_attempted) {
			s->mac_attempted = true;
			s->disable_ack = false; s->disable_event = false;
			s->phase = CTN_DISABLE;
			goto again;
		}
		/* K52 does not configure reports on the initial ENABLE ACK.
		 * Wait for the normal pen/MAC transaction before the first INFO
		 * command. Unknown reset defaults are not an acknowledged OFF.
		 * Retire a known active setting while the pen session exists.
		 * Physical loss cancels that session without inventing an OFF ACK.
		 */
		if ((ctn730_protocol_report_applicable(s) &&
		     (!s->report_known || s->report_active != s->report_target)) ||
		    (!s->report_target && s->report_known && s->report_active &&
		     s->attached && s->normal_device && s->have_mac)) {
			s->report_requested = s->report_target;
			s->phase = CTN_REPORT;
			goto again;
		}
		if (allow_session && s->app_pending && s->attached && s->have_mac) {
			s->app_connected = false; s->app_received = false;
			s->app_success = false; s->app_result = false;
			s->phase = CTN_APP_ENABLE;
			goto again;
		}
		return 0;
	case CTN_DISABLE:
		if (s->disable_ack && s->disable_event) {
			if (!s->attached) { s->phase = CTN_ENABLE; goto again; }
			s->phase = CTN_RF_ON;
			s->rf_ready_ms = now_ms + 50; /* Actual K52 MAC delay. */
			*delay = 50;
			return 0;
		}
		if (s->disable_ack)
			return 0; /* The physical DISABLE event is still required. */
		cmd->opcode = 0x11;
		break;
	case CTN_RF_ON:
		if (!s->attached) { s->phase = CTN_ENABLE; goto again; }
		if (now_ms < s->rf_ready_ms) {
			*delay = s->rf_ready_ms - now_ms;
			return 0;
		}
		cmd->opcode = 6; cmd->count = 1; cmd->data[0] = 1;
		break;
	case CTN_MAC:
		if (!s->attached) { s->phase = CTN_RF_OFF; goto again; }
		cmd->opcode = 6; cmd->count = 3;
		cmd->data[0] = 9; cmd->data[1] = 0x10; cmd->data[2] = 1;
		break;
	case CTN_RF_OFF:
		cmd->opcode = 6; cmd->count = 1; cmd->data[0] = 2;
		break;
	case CTN_REPORT:
		cmd->opcode = 7; cmd->count = 2;
		cmd->data[0] = 0; cmd->data[1] = s->report_requested;
		break;
	case CTN_APP_ENABLE:
		cmd->opcode = 0x20;
		break;
	case CTN_APP_CONNECT:
		if (!s->attached) { s->phase = CTN_APP_DISABLE; goto again; }
		if (!s->app_connected)
			return 0;
		s->phase = CTN_APP_SEND;
		goto again;
	case CTN_APP_SEND:
		if (!s->attached) { s->phase = CTN_APP_DISABLE; goto again; }
		if (!s->param_len || s->param_len > sizeof(s->param))
			return -EINVAL;
		cmd->opcode = 0x23; cmd->count = s->param_len + 1;
		cmd->data[0] = 1;
		memcpy(cmd->data + 1, s->param, s->param_len);
		break;
	case CTN_APP_REPLY:
		if (!s->attached) { s->phase = CTN_APP_DISABLE; goto again; }
		if (!s->app_received)
			return 0;
		s->phase = CTN_APP_DISABLE;
		goto again;
	case CTN_APP_DISABLE:
		cmd->opcode = 0x21;
		break;
	case CTN_WAIT_NORMAL:
	case CTN_STOPPED:
	case CTN_FAULT:
		return 0;
	default:
		return -EINVAL;
	}
	s->pending = cmd->opcode;
	return 1;
}

static int ctn730_protocol_receive(struct ctn730_protocol *s, u8 tag,
		const u8 *data, size_t count, bool *changed)
{
	u8 op = tag & 0x3f, type = tag & 0xc0;
	int state;
	bool nonzero = false, not_ff = false;
	unsigned int i;

	s->messages++;
	if (type == 0x40) {
		/* K52 ignores RESET responses; only the NORMAL boot event is
		 * readiness. Do not validate a status byte that we do not consume.
		 */
		if (op == 0 || s->pending != op) { s->ignored++; return 0; }
		if (!count)
			return -EPROTO;
		s->firmware_status = data[0];
		if (data[0]) {
			if (!s->attached && (s->phase == CTN_RF_ON || s->phase == CTN_MAC)) {
				s->mac_error = -ENODEV; s->pending = -1;
				s->phase = CTN_RF_OFF; return 0;
			}
			return -EIO;
		}
		switch (s->phase) {
		case CTN_ENABLE:
			s->phase = CTN_IDLE;
			break;
		case CTN_DISABLE:
			s->disable_ack = true;
			break;
		case CTN_RF_ON:
			s->phase = CTN_MAC;
			break;
		case CTN_MAC:
			if (count < 7)
				return -EPROTO;
			for (i = 0; i < 6; i++) {
				nonzero |= data[i + 1] != 0;
				not_ff |= data[i + 1] != 0xff;
			}
			s->have_mac = s->attached && nonzero && not_ff;
			if (s->have_mac) {
				memcpy(s->mac, data + 1, 6); s->mac_error = 0;
				*changed = true;
			} else {
				s->mac_error = -EBADMSG;
			}
			s->phase = CTN_RF_OFF;
			break;
		case CTN_RF_OFF:
			s->phase = CTN_ENABLE;
			break;
		case CTN_REPORT:
			s->report_active = s->report_requested;
			s->report_known = true;
			s->phase = CTN_IDLE;
			break;
		case CTN_APP_ENABLE:
			s->phase = s->attached ? CTN_APP_CONNECT : CTN_APP_DISABLE;
			break;
		case CTN_APP_SEND:
			s->phase = s->attached ? CTN_APP_REPLY : CTN_APP_DISABLE;
			break;
		case CTN_APP_DISABLE:
			s->app_pending = false; s->app_connected = false;
			s->app_result = true; s->phase = CTN_IDLE;
			*changed = true;
			break;
		default:
			return -EPROTO;
		}
		s->pending = -1;
		return 0;
	}
	if (type != 0x80) { s->ignored++; return 0; }
	switch (op) {
	case 0:
		if (!count)
			return -EPROTO;
		if (s->phase != CTN_WAIT_NORMAL)
			return -ECONNRESET;
		if (data[0] == 1 && !s->requested_normal) {
			s->pending = -1; s->phase = CTN_REQUEST_NORMAL;
			return 0;
		}
		if (data[0] != 0)
			return -EOPNOTSUPP;
		if (count < 3)
			return -EPROTO;
		s->firmware[0] = data[1]; s->firmware[1] = data[2];
		s->firmware_ready = true; s->pending = -1;
		s->phase = CTN_ENABLE; *changed = true;
		break;
	case 0x12:
		if (!count)
			return -EPROTO;
		s->last_device_event = data[0];
		if (data[0] == 0) {
			if (count < 8)
				return -EPROTO;
			if (!s->uid_valid || memcmp(s->uid, data + 1, 7)) {
				ctn730_protocol_end_reports(s);
				s->have_mac = false; s->mac_attempted = false;
				memset(s->mac, 0, 6);
			}
			memcpy(s->uid, data + 1, 7); s->uid_valid = true;
			s->normal_device = true;
			if (!s->attached) *changed = true;
			s->attached = true;
		} else if (data[0] == 2) {
			if (s->attached) *changed = true;
			ctn730_protocol_end_reports(s);
			s->attached = false; s->normal_device = false;
			s->uid_valid = false; s->have_mac = false;
			s->mac_attempted = false; s->level = -1; s->charge_state = 0;
			memset(s->mac, 0, 6);
			if (s->pending < 0 && (s->phase == CTN_APP_CONNECT || s->phase == CTN_APP_REPLY))
				s->phase = CTN_APP_DISABLE;
		} else if (data[0] == 4 || data[0] == 5) {
			if (!s->attached) *changed = true;
			s->attached = true; s->normal_device = false;
		} else if (data[0] == 3) {
			s->normal_device = false;
			s->charge_state = 3; *changed = true;
		}
		break;
	case 0x11:
		if (!count)
			return -EPROTO;
		if (data[0] == 1)
			return -EOVERFLOW; /* Preserve actual firmware overtemperature stop. */
		if (data[0] == 0 && s->phase == CTN_DISABLE)
			s->disable_event = true;
		break;
	case 0x14:
		if (!count || data[0] > 2)
			return -EPROTO;
		s->last_charge_event = data[0]; state = data[0] + 1;
		/* K52 suppresses the brief intentional MAC-acquisition pause. */
		if (data[0] == 2 && s->phase >= CTN_DISABLE && s->phase <= CTN_RF_OFF)
			break;
		if (s->charge_state != state) { s->charge_state = state; *changed = true; }
		break;
	case 0x15:
		if (!count)
			return -EPROTO;
		state = data[0] <= 100 ? data[0] : -1;
		if (data[0] > 100 && data[0] != 0xff) s->invalid_levels++;
		if (s->level != state) { s->level = state; *changed = true; }
		break;
	case 0x22:
		if (!count)
			return -EPROTO;
		s->app_connected = data[0] == 0;
		break;
	case 0x24:
		if (!count)
			return -EPROTO;
		if (data[0] == 1) {
			s->app_received = true;
			s->app_success = count >= 5 && data[1] == 0xaa &&
				data[2] == 0x55 && data[3] == 0xcc && data[4] == 0x33;
			s->app_error = s->app_success ? 0 : -EBADMSG;
		}
		break;
	default:
		s->ignored++;
		break;
	}
	return 0;
}

#endif

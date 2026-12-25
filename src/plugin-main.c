/* LAN Audio: filtr "nadajnik" + źródło "odbiornik" (Windows, UDP, float stereo) */
#include <winsock2.h>
#include <ws2tcpip.h>
#include <obs-module.h>
#include <util/platform.h>

OBS_DECLARE_MODULE()

#define MAGIC 0x314E414Cu          /* "LAN1" */
#define PKT_FRAMES 160             /* 1280 B audio, bez fragmentacji */
#define FIFO_FRAMES 48000
#define BLOCK 480                  /* 10 ms przy 48 kHz */

struct packet {
	uint32_t magic, seq, rate, frames;
	float pcm[PKT_FRAMES * 2];
};
#define HDR (4 * sizeof(uint32_t))

/* ---------------- NADAJNIK ---------------- */
struct sender {
	SOCKET sock;
	struct sockaddr_in addr;
	uint32_t seq;
};

static const char *tx_name(void *u) { UNUSED_PARAMETER(u); return "LAN Audio: nadajnik"; }

static void tx_update(void *data, obs_data_t *s)
{
	struct sender *tx = data;
	tx->addr.sin_family = AF_INET;
	tx->addr.sin_port = htons((u_short)obs_data_get_int(s, "port"));
	inet_pton(AF_INET, obs_data_get_string(s, "ip"), &tx->addr.sin_addr);
}

static void *tx_create(obs_data_t *s, obs_source_t *src)
{
	UNUSED_PARAMETER(src);
	struct sender *tx = bzalloc(sizeof(*tx));
	tx->sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
	tx_update(tx, s);
	return tx;
}

static void tx_destroy(void *data)
{
	struct sender *tx = data;
	closesocket(tx->sock);
	bfree(tx);
}

static struct obs_audio_data *tx_audio(void *data, struct obs_audio_data *a)
{
	struct sender *tx = data;
	const float *l = (const float *)a->data[0];
	const float *r = a->data[1] ? (const float *)a->data[1] : l;
	struct packet p;
	p.magic = MAGIC;
	p.rate = audio_output_get_sample_rate(obs_get_audio());

	for (uint32_t off = 0; off < a->frames; off += p.frames) {
		p.frames = a->frames - off;
		if (p.frames > PKT_FRAMES)
			p.frames = PKT_FRAMES;
		p.seq = tx->seq++;
		for (uint32_t i = 0; i < p.frames; i++) {
			p.pcm[i * 2] = l[off + i];
			p.pcm[i * 2 + 1] = r[off + i];
		}
		sendto(tx->sock, (const char *)&p, (int)(HDR + p.frames * 8), 0,
		       (struct sockaddr *)&tx->addr, sizeof(tx->addr));
	}
	return a;
}

static void tx_defaults(obs_data_t *s)
{
	obs_data_set_default_string(s, "ip", "192.168.1.100");
	obs_data_set_default_int(s, "port", 5005);
}

static obs_properties_t *tx_props(void *u)
{
	UNUSED_PARAMETER(u);
	obs_properties_t *p = obs_properties_create();
	obs_properties_add_text(p, "ip", "IP odbiornika", OBS_TEXT_DEFAULT);
	obs_properties_add_int(p, "port", "Port UDP", 1024, 65535, 1);
	return p;
}

/* ------------- NADAJNIK CAŁEGO MIKSU (ścieżka 1) ------------- */
static void mix_audio(void *data, size_t mix_idx, struct audio_data *in)
{
	UNUSED_PARAMETER(mix_idx);
	struct obs_audio_data a = {0};
	a.data[0] = in->data[0];
	a.data[1] = in->data[1];
	a.frames = in->frames;
	tx_audio(data, &a);
}

static const char *mix_name(void *u) { UNUSED_PARAMETER(u); return "LAN Audio: nadajnik (cały miks)"; }

static void *mix_create(obs_data_t *s, obs_source_t *src)
{
	void *tx = tx_create(s, src);
	struct audio_convert_info conv = {0};
	conv.samples_per_sec = audio_output_get_sample_rate(obs_get_audio());
	conv.format = AUDIO_FORMAT_FLOAT_PLANAR;
	conv.speakers = SPEAKERS_STEREO;
	obs_add_raw_audio_callback(0, &conv, mix_audio, tx);
	return tx;
}

static void mix_destroy(void *data)
{
	obs_remove_raw_audio_callback(0, mix_audio, data);
	tx_destroy(data);
}

/* ---------------- ODBIORNIK ---------------- */
struct receiver {
	obs_source_t *source;
	HANDLE thread;
	volatile LONG stop;
	int port, target_ms;

	SOCKET sock;
	float hist[4][2];          /* ostatnie próbki wejściowe */
	double pos;
	uint32_t in_rate, out_rate, next_seq;
	bool have_seq, playing;
	float fifo[FIFO_FRAMES * 2];
	uint32_t head, count;      /* w ramkach */
	double avg;
	int delta;
	uint32_t lost, underruns, trims;
};

static void fifo_drop(struct receiver *rx, uint32_t n)
{
	rx->head = (rx->head + n) % FIFO_FRAMES;
	rx->count -= n;
}

/* Resampler (interpolacja Hermite'a). delta > 0 daje więcej próbek. */
static void resample_push(struct receiver *rx, const float *pcm, int frames)
{
	double ratio = (double)rx->in_rate / ((double)rx->out_rate + rx->delta);

	for (int i = 0; i < frames; i++) {
		memmove(rx->hist, rx->hist + 1, sizeof(rx->hist[0]) * 3);
		rx->hist[3][0] = pcm[i * 2];
		rx->hist[3][1] = pcm[i * 2 + 1];

		for (; rx->pos < 1.0; rx->pos += ratio) {
			if (rx->count == FIFO_FRAMES)
				fifo_drop(rx, 1);
			uint32_t w = (rx->head + rx->count++) % FIFO_FRAMES;
			float t = (float)rx->pos;

			for (int c = 0; c < 2; c++) {
				float y0 = rx->hist[0][c], y1 = rx->hist[1][c];
				float y2 = rx->hist[2][c], y3 = rx->hist[3][c];
				float c1 = 0.5f * (y2 - y0);
				float c2 = y0 - 2.5f * y1 + 2.0f * y2 - 0.5f * y3;
				float c3 = 0.5f * (y3 - y0) + 1.5f * (y1 - y2);
				rx->fifo[w * 2 + c] = ((c3 * t + c2) * t + c1) * t + y1;
			}
		}
		rx->pos -= 1.0;
	}
}

static void drain_socket(struct receiver *rx)
{
	static const float silence[PKT_FRAMES * 2] = {0};
	struct packet p;
	int len;

	while ((len = recv(rx->sock, (char *)&p, sizeof(p), 0)) > 0) {
		if (len < (int)HDR || p.magic != MAGIC || !p.frames ||
		    p.frames > PKT_FRAMES || len != (int)(HDR + p.frames * 8) ||
		    p.rate < 8000 || p.rate > 192000)
			continue;
		rx->in_rate = p.rate;
		if (rx->have_seq) {
			int32_t gap = (int32_t)(p.seq - rx->next_seq);
			if (gap < 0 && gap > -50)
				continue; /* spóźniony lub duplikat */
			if (gap > 0 && gap < 50) {
				rx->lost += gap;
				while (gap--)
					resample_push(rx, silence, PKT_FRAMES);
			}
		}
		rx->have_seq = true;
		rx->next_seq = p.seq + 1;
		resample_push(rx, p.pcm, (int)p.frames);
	}
}

static DWORD WINAPI rx_thread(LPVOID data)
{
	struct receiver *rx = data;
	rx->out_rate = audio_output_get_sample_rate(obs_get_audio());
	const uint32_t target = rx->out_rate * rx->target_ms / 1000;
	const uint32_t limit = target + rx->out_rate * 120 / 1000;
	const uint64_t step = 1000000000ULL * BLOCK / rx->out_rate;
	uint64_t ts = os_gettime_ns();
	uint32_t tick = 0;
	float block[BLOCK * 2];

	while (!rx->stop) {
		os_sleepto_ns(ts += step);
		if (os_gettime_ns() > ts + 200000000ULL)
			ts = os_gettime_ns(); /* po zwiesze nie nadrabiaj */
		drain_socket(rx);

		if (!rx->playing) {
			if (rx->count < target)
				continue;
			rx->playing = true;
			rx->avg = rx->count;
		}
		if (rx->count > limit) {
			fifo_drop(rx, rx->count - target);
			rx->avg = target;
			rx->trims++;
		}
		if (rx->count < BLOCK) {
			rx->playing = false;
			rx->underruns++;
			continue;
		}

		/* średnia z ok. 2 s wygładza jitter i paczki po 1024 próbki */
		rx->avg += 0.005 * ((double)rx->count - rx->avg);

		for (uint32_t i = 0; i < BLOCK; i++) {
			uint32_t r = (rx->head + i) % FIFO_FRAMES;
			block[i * 2] = rx->fifo[r * 2];
			block[i * 2 + 1] = rx->fifo[r * 2 + 1];
		}
		fifo_drop(rx, BLOCK);

		struct obs_source_audio a = {0};
		a.data[0] = (const uint8_t *)block;
		a.frames = BLOCK;
		a.speakers = SPEAKERS_STEREO;
		a.format = AUDIO_FORMAT_FLOAT;
		a.samples_per_sec = rx->out_rate;
		a.timestamp = ts;
		obs_source_output_audio(rx->source, &a);

		if (++tick % 100 == 0) { /* co ok. 1 s */
			int d = (int)(-(rx->avg - target) * 0.05);
			int max = rx->out_rate / 1000; /* 0,1% */
			rx->delta = d > max ? max : d < -max ? -max : d;
		}
		if (tick % 3000 == 0) /* co ok. 30 s */
			blog(LOG_INFO,
			     "[lan-audio] bufor %.1f ms, korekta %d próbek/s, "
			     "zgubione %u, braki %u, przycięcia %u",
			     rx->avg * 1000.0 / rx->out_rate, rx->delta,
			     rx->lost, rx->underruns, rx->trims);
	}
	return 0;
}

static void rx_stop(struct receiver *rx)
{
	if (rx->thread) {
		InterlockedExchange(&rx->stop, 1);
		WaitForSingleObject(rx->thread, INFINITE);
		CloseHandle(rx->thread);
		rx->thread = NULL;
	}
	if (rx->sock != INVALID_SOCKET)
		closesocket(rx->sock);
	rx->sock = INVALID_SOCKET;
}

static void rx_update(void *data, obs_data_t *s)
{
	struct receiver *rx = data;
	rx_stop(rx);
	rx->port = (int)obs_data_get_int(s, "port");
	rx->target_ms = (int)obs_data_get_int(s, "buffer");
	rx->head = rx->count = rx->in_rate = 0;
	rx->lost = rx->underruns = rx->trims = 0;
	rx->delta = 0;
	rx->pos = 0;
	memset(rx->hist, 0, sizeof(rx->hist));
	rx->have_seq = rx->playing = false;
	rx->stop = 0;

	struct sockaddr_in addr = {0};
	addr.sin_family = AF_INET;
	addr.sin_port = htons((u_short)rx->port);
	rx->sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
	u_long nonblock = 1;
	ioctlsocket(rx->sock, FIONBIO, &nonblock);
	if (bind(rx->sock, (struct sockaddr *)&addr, sizeof(addr)) != 0) {
		blog(LOG_WARNING, "[lan-audio] port %d zajęty", rx->port);
		return;
	}
	rx->thread = CreateThread(NULL, 0, rx_thread, rx, 0, NULL);
}

static const char *rx_name(void *u) { UNUSED_PARAMETER(u); return "LAN Audio: odbiornik"; }

static void *rx_create(obs_data_t *s, obs_source_t *src)
{
	struct receiver *rx = bzalloc(sizeof(*rx));
	rx->source = src;
	rx->sock = INVALID_SOCKET;
	rx_update(rx, s);
	return rx;
}

static void rx_destroy(void *data)
{
	rx_stop(data);
	bfree(data);
}

static void rx_defaults(obs_data_t *s)
{
	obs_data_set_default_int(s, "port", 5005);
	obs_data_set_default_int(s, "buffer", 40);
}

static obs_properties_t *rx_props(void *u)
{
	UNUSED_PARAMETER(u);
	obs_properties_t *p = obs_properties_create();
	obs_properties_add_int(p, "port", "Port UDP", 1024, 65535, 1);
	obs_properties_add_int(p, "buffer", "Bufor (ms)", 25, 200, 5);
	return p;
}

/* ---------------- REJESTRACJA ---------------- */
static struct obs_source_info tx_info = {
	.id = "lan_audio_tx",
	.type = OBS_SOURCE_TYPE_FILTER,
	.output_flags = OBS_SOURCE_AUDIO,
	.get_name = tx_name,
	.create = tx_create,
	.destroy = tx_destroy,
	.update = tx_update,
	.filter_audio = tx_audio,
	.get_defaults = tx_defaults,
	.get_properties = tx_props,
};

static struct obs_source_info mix_info = {
	.id = "lan_audio_mix_tx",
	.type = OBS_SOURCE_TYPE_INPUT,
	.output_flags = OBS_SOURCE_AUDIO,
	.get_name = mix_name,
	.create = mix_create,
	.destroy = mix_destroy,
	.update = tx_update,
	.get_defaults = tx_defaults,
	.get_properties = tx_props,
};

static struct obs_source_info rx_info = {
	.id = "lan_audio_rx",
	.type = OBS_SOURCE_TYPE_INPUT,
	.output_flags = OBS_SOURCE_AUDIO,
	.get_name = rx_name,
	.create = rx_create,
	.destroy = rx_destroy,
	.update = rx_update,
	.get_defaults = rx_defaults,
	.get_properties = rx_props,
};

bool obs_module_load(void)
{
	WSADATA wsa;
	if (WSAStartup(MAKEWORD(2, 2), &wsa) != 0)
		return false;
	obs_register_source(&tx_info);
	obs_register_source(&mix_info);
	obs_register_source(&rx_info);
	return true;
}

void obs_module_unload(void)
{
	WSACleanup();
}

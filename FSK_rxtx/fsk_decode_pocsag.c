
/*
*   by dl8mcg Nov. 2026 to Dec. 2026      2FSK - POCSAG - Decoder
*/

#include <stdlib.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "config.h"
#include "buffer.h"
#include <windows.h>

#define syncword 0x7CD215D8
#define idleword 0x7A89C197

#define POCSAG_HEX_DUMP      0   /* 1 = zusätzlich Rohworte als Hex ausgeben */
#define POCSAG_UMLAUTE_CP850 0   /* 1 = DIN-66003-Umlaute auf CP850-Konsole abbilden */
#define POCSAG_STATS         1   /* 1 = pro Batch Statistik (korrigiert/fehlerhaft) ausgeben */

/* Fehlerschutz */
#ifndef POCSAG_SYNC_MAX_ERR
#define POCSAG_SYNC_MAX_ERR  2   /* Sync-Wort: max. Hamming-Abstand */
#endif
#ifndef POCSAG_MAX_ERR_MSG
#define POCSAG_MAX_ERR_MSG   2   /* max. korrigierte Bitfehler pro Nachrichtenwort (0..2) */
#endif
#ifndef POCSAG_MAX_ERR_ADDR
#define POCSAG_MAX_ERR_ADDR  1   /* max. korrigierte Bitfehler pro Adresswort (0..2) */
#endif

static uint32_t word_count = 0;
static uint32_t bit_count = 0;

static void state_sync(uint32_t codeword);
static void state_frames(uint32_t codeword);
static void (*smPocsag)(uint32_t codeword) = state_sync;      // Initialzustand

static uint32_t shift_reg = 0;          // Schieberegister 

/* ---------- BCH(31,21) + Parität ---------- */

#define BCH_POLY 0x769u          /* x^10+x^9+x^8+x^6+x^5+x^3+1 */

static uint32_t syn_err[1024];   /* Fehlermuster (31 Bit) je Syndrom */
static uint8_t  syn_w[1024];     /* Gewicht des Fehlermusters (1 oder 2), 0 = nicht korrigierbar */
static int      syn_ready = 0;

static int popcount32(uint32_t v)
{
	v = v - ((v >> 1) & 0x55555555u);
	v = (v & 0x33333333u) + ((v >> 2) & 0x33333333u);
	return (int)((((v + (v >> 4)) & 0x0F0F0F0Fu) * 0x01010101u) >> 24);
}

/* Syndrom eines 31-Bit-Wortes (= Rest der Polynomdivision durch BCH_POLY) */
static uint32_t bch_syndrome(uint32_t c31)
{
	int i;
	for (i = 30; i >= 10; i--)
		if (c31 & (1u << i))
			c31 ^= (BCH_POLY << (i - 10));
	return c31 & 0x3FFu;
}

static void bch_build_table(void)
{
	int i, j;
	uint32_t e, s;

	memset(syn_err, 0, sizeof(syn_err));
	memset(syn_w, 0, sizeof(syn_w));
	for (i = 0; i < 31; i++)                     /* alle 1-Bit-Fehler */
	{
		e = 1u << i;
		s = bch_syndrome(e);
		syn_err[s] = e;
		syn_w[s] = 1;
	}
	for (i = 0; i < 31; i++)                     /* alle 2-Bit-Fehler */
		for (j = i + 1; j < 31; j++)
		{
			e = (1u << i) | (1u << j);
			s = bch_syndrome(e);
			syn_err[s] = e;                      /* Syndrome sind eindeutig (d = 5) */
			syn_w[s] = 2;
		}
	syn_ready = 1;
}

/* Prüft/korrigiert ein 32-Bit-Codewort (Bit 31 zuerst empfangen, Bit 0 = Parität).
   Rückgabe: Anzahl korrigierter Bitfehler (0..maxerr), oder -1 wenn nicht korrigierbar. */
static int bch_fix(uint32_t* cw, int maxerr)
{
	uint32_t c31 = *cw >> 1;
	uint32_t s = bch_syndrome(c31);
	uint32_t fixed;
	int nerr = 0;

	if (!syn_ready)
		bch_build_table();

	if (s != 0)
	{
		if (syn_w[s] == 0)
			return -1;
		c31 ^= syn_err[s];
		nerr = syn_w[s];
	}
	fixed = (c31 << 1) | (*cw & 1u);
	if (popcount32(fixed) & 1)                   /* Gesamtparität muss gerade sein */
	{
		fixed ^= 1u;                             /* Paritätsbit selbst war falsch */
		nerr++;
	}
	if (nerr > maxerr)
		return -1;
	*cw = fixed;
	return nerr;
}

/* ---------- Nachrichtenauswertung ---------- */

typedef struct {
	int      in_message;   /* 1 = Nachricht läuft (auch über Batchgrenzen) */
	int      mode;         /* Funktionsbits: 0 = numerisch, 3 = alphanumerisch */
	uint32_t address;      /* 21-Bit-Identität (RIC) */
	int      ended;        /* Alpha: EOT/ETX empfangen */
	unsigned chr;          /* Alpha: Zeichenakkumulator (7 Bit, LSB zuerst) */
	int      nbits;        /* Alpha: bereits gesammelte Bits */
	int      chr_bad;      /* Alpha: aktuelles Zeichen enthält Bits aus fehlerhaftem Wort */
} pocsag_msg_t;

static pocsag_msg_t msg = { 0, 0, 0, 0, 0, 0, 0 };

#if POCSAG_STATS
static uint32_t st_fixed = 0, st_bad = 0;
#endif

/* kleiner Ausgabepuffer, wird pro Codewort einmal in den Ringpuffer geschrieben */
static char outbuf[96];
static int  outlen = 0;

static void out_flush(void)
{
	if (outlen > 0)
	{
		outbuf[outlen] = '\0';
		writeToRingBufferFormatted("%s", outbuf);
		outlen = 0;
	}
}

static void out_char(char c)
{
	if (outlen >= (int)sizeof(outbuf) - 1)
		out_flush();
	outbuf[outlen++] = c;
}

static unsigned rev4(unsigned c)
{
	return ((c & 1u) << 3) | ((c & 2u) << 1) | ((c & 4u) >> 1) | ((c & 8u) >> 3);
}

static void put_alpha(unsigned c, int bad)
{
	if (msg.ended) return;
	if (bad) { out_char('_'); return; }                      /* Platzhalter */
	if (c == 0x04 || c == 0x03) { msg.ended = 1; return; }   /* EOT / ETX */
	if (c == 0x00 || c == 0x0D) return;                      /* Füllzeichen / CR */
	if (c == 0x0A) { out_char('\n'); return; }
	if (c < 0x20 || c == 0x7F) return;                       /* Steuerzeichen */
#if POCSAG_UMLAUTE_CP850
	switch (c)   /* DIN 66003: [ \ ] { | } ~ = Ä Ö Ü ä ö ü ß */
	{
	case 0x5B: out_char((char)0x8E); return;
	case 0x5C: out_char((char)0x99); return;
	case 0x5D: out_char((char)0x9A); return;
	case 0x7B: out_char((char)0x84); return;
	case 0x7C: out_char((char)0x94); return;
	case 0x7D: out_char((char)0x81); return;
	case 0x7E: out_char((char)0xE1); return;
	}
#endif
	out_char((char)c);
}

static void end_message(void)
{
	if (msg.in_message)
		out_char('\n');
	msg.in_message = 0;
	msg.ended = 0;
	msg.chr = 0;
	msg.nbits = 0;
	msg.chr_bad = 0;
}

/* bad = 1: Wort nicht korrigierbar, nur Platzhalter ausgeben (Bitzählung bleibt erhalten) */
static void message_word(uint32_t cw, int bad)
{
	static const char num[16] = { '0','1','2','3','4','5','6','7','8','9',
								  '?','U',' ','-',']','[' };
	uint32_t payload = bad ? 0u : ((cw >> 11) & 0xFFFFFu);   /* Bits 2..21; erstes Bit = Bit 19 */
	int i;

	if (msg.mode == 0)                           /* numerisch: 5 x 4 Bit */
	{
		for (i = 0; i < 5; i++)
		{
			unsigned chunk = (payload >> (16 - 4 * i)) & 0xFu;
			out_char(bad ? '_' : num[rev4(chunk)]);  /* Bit 1 wird zuerst gesendet */
		}
	}
	else if (msg.mode == 3)                      /* alpha: 7 Bit, LSB zuerst */
	{
		for (i = 19; i >= 0; i--)
		{
			msg.chr |= ((payload >> i) & 1u) << msg.nbits;
			if (bad)
				msg.chr_bad = 1;
			if (++msg.nbits == 7)
			{
				put_alpha(msg.chr, msg.chr_bad);
				msg.chr = 0;
				msg.nbits = 0;
				msg.chr_bad = 0;
			}
		}
	}
	else                                         /* Funktion 1/2: Rohdaten */
	{
		out_flush();
		if (bad)
			writeToRingBufferFormatted("[?????]");
		else
			writeToRingBufferFormatted("[%05X]", (unsigned)payload);
	}
}

/* idx = Position des Wortes im Batch (0..15), Frame = idx / 2
   nerr = Anzahl korrigierter Bitfehler, -1 = nicht korrigierbar */
static void decode_word(uint32_t cw, uint32_t idx, int nerr)
{
	if (nerr < 0)                                /* Wort verloren */
	{
		if (msg.in_message)
			message_word(0, 1);
	}
	else if (cw == idleword)
	{
		end_message();
	}
	else if (cw & 0x80000000u)                   /* Bit 1 = 1: Nachrichtenwort */
	{
		if (msg.in_message)
			message_word(cw, 0);
	}
	else if (nerr > POCSAG_MAX_ERR_ADDR)         /* Adresswort mit zu vielen Fehlern: nicht trauen */
	{
		if (msg.in_message)
			message_word(0, 1);
	}
	else                                         /* Bit 1 = 0: Adresswort */
	{
		end_message();
		out_flush();                             /* Newline der vorigen Nachricht zuerst ausgeben */
		msg.address = (((cw >> 13) & 0x3FFFFu) << 3) | (idx / 2);
		msg.mode = (int)((cw >> 11) & 3u);       /* Funktionsbits */
		msg.in_message = 1;
		writeToRingBufferFormatted("RIC %07u F%d: ", (unsigned)msg.address, msg.mode);
	}
	out_flush();
}

/* ---------- Zustandsautomat ---------- */

void process_pocsag(uint8_t bit)
{
	shift_reg = (shift_reg << 1) | (bit & 1u);
	bit_count++;
	if (bit_count >= 32)
	{
		smPocsag(shift_reg);
	}
}

void state_sync(uint32_t codeword)
{
	if (popcount32(codeword ^ (uint32_t)syncword) <= POCSAG_SYNC_MAX_ERR)
	{
		shift_reg = 0;
		bit_count = 0;
		word_count = 0;
		smPocsag = state_frames;
#if POCSAG_HEX_DUMP
		writeToRingBufferFormatted("0x%08X\n", codeword);
#endif
	}
}

void state_frames(uint32_t codeword)
{
	int nerr;

	bit_count = 0;

#if POCSAG_HEX_DUMP
	writeToRingBufferFormatted("0x%08X ", codeword);
#endif
	nerr = bch_fix(&codeword, POCSAG_MAX_ERR_MSG);   /* codeword wird ggf. korrigiert */
#if POCSAG_STATS
	if (nerr > 0) st_fixed++;
	if (nerr < 0) st_bad++;
#endif
	decode_word(codeword, word_count, nerr);         /* word_count = 0..15 */
	word_count++;

	if (word_count == 16)
	{
#if POCSAG_HEX_DUMP
		writeToRingBufferFormatted("\n");
#endif
#if POCSAG_STATS
		writeToRingBufferFormatted("\n\n<Batch: %u korrigiert, %u fehlerhaft>\n", st_fixed, st_bad);
		st_fixed = st_bad = 0;
#endif
		smPocsag = state_sync;
	}
}



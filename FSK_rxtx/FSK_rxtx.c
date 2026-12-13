/*
*   by dl8mcg Jan. 2025 to Dec. 2026       Hauptprogramm
*/

#include <stdio.h>
#include "console_rx.h"
#include <stdlib.h>
#include <string.h>
#include <windows.h>
#include <conio.h>      
#include <stdint.h>
#include "config.h"

#if demod_int
#include "fsk_demod_int.h"    // <-- nicht löschen
#else
#include "fsk_demod_float.h"  // <-- nicht löschen
#endif

#include "fsk_decode_rtty.h"
#include "sampleprocessing.h"
#include "fsk_decode_ascii.h"
#include "fsk_decode_ax25.h"
#include "buffer.h"

#define KEY_PGUP   73
#define KEY_PGDN   81

uint8_t modus = 1;


// Prüft, ob ein Tastendruck vorliegt, ohne auf Eingabe zu warten.
// Normale Tasten werden direkt zurückgegeben.
// Bei erweiterten Tasten (Pfeiltasten, Funktionstasten usw.)
// wird das Präfixbyte (0x00 oder 0xE0) verworfen und der
// eigentliche Tastencode zurückgegeben.
// Rückgabewert:
//   >= 0 : Tastencode
//   -1   : keine Taste gedrückt
int read_key(void)
{
    int key;
    if (_kbhit())
    {
        key = _getch(); 
        if (key == 0 || key == 0xE0)
        {
            return _getch();  
        }
        return key;
    }
    return -1;
}

void setmodus(modus)
{
#if demod_int   
    // Modus setzen für die integer-Version von fsk_demod
    switch (modus)
    {
        case 1: init_fsk_demod_int(FSK_RTTY_45_BAUD_170Hz); break;
        case 2: init_fsk_demod_int(FSK_RTTY_50_BAUD_85Hz); break;
        case 3: init_fsk_demod_int(FSK_RTTY_50_BAUD_450Hz); break;
        case 4: init_fsk_demod_int(FSK_EFR_200_BAUD_340Hz); break;
        case 5: init_fsk_demod_int(FSK_ASCII_300_BAUD_850Hz); break;
        case 6: init_fsk_demod_int(FSK_AX25_1200_BAUD_1000Hz); break;
        case 7: init_fsk_demod_int(FSK_AX25_9600_BAUD); break;
	    case 8: init_fsk_demod_int(FSK_SITORB_100_BAUD); break;
        case 9: init_fsk_demod_int(FSK_POCSAG_1200_BAUD); break;
    }
#else
    // Modus setzen für die floating-point-Version von fsk_demod
    switch (modus)
    {
        case 1: init_fsk_demod_float(FSK_RTTY_45_BAUD_170Hz); break;
        case 2: init_fsk_demod_float(FSK_RTTY_50_BAUD_85Hz); break;
        case 3: init_fsk_demod_float(FSK_RTTY_50_BAUD_450Hz); break;
        case 4: init_fsk_demod_float(FSK_EFR_200_BAUD_340Hz); break;
        case 5: init_fsk_demod_float(FSK_ASCII_300_BAUD_850Hz); break;
        case 6: init_fsk_demod_float(FSK_AX25_1200_BAUD_1000Hz); break;
        case 7: init_fsk_demod_float(FSK_AX25_9600_BAUD); break;
        case 8: init_fsk_demod_float(FSK_SITORB_100_BAUD); break;
		case 9: init_fsk_demod_float(FSK_POCSAG_1200_BAUD); break;
    }
#endif
}

int main(int argc, char* argv[])
{
    /*
    * --------------------------------------------------------
    * Wurde diese EXE als RX-Konsolenprozess gestartet?
    * --------------------------------------------------------
    */
    if (argc >= 4 && strcmp(argv[1], "--console") == 0)
    {
        return console_child( argv[2], argv[3] );
    }


    /*
     * --------------------------------------------------------
     * Normaler FSK-RX/TX-Hauptprozess
     * --------------------------------------------------------
     */
    
    // Eingabe- und Ausgabecodepage der Konsole auf Windows-1252 setzen,
    // damit empfangene und ausgegebene Zeichen (z.B. Umlaute) unverändert
    // als CP1252 interpretiert und dargestellt werden.
	SetConsoleCP(1252);             
    SetConsoleOutputCP(1252);

    printf("                           RYTLTYTL                                          by dl8mcg 2026\n\n");
    printf("            Mit den Page-Up- und Pade-Down-Tasten den Modus auszuwählen \n\n");

    if (console_rx_open("FSK RX"))
    {
        printf("RX-Konsole konnte nicht geöffnet werden.\n");
    }

    if (console_pkt_open("FSK PACKETS"))
    {
        printf("Packet-Konsole konnte nicht geöffnet werden.\n");
    }

    initialize_audiostream();
#if demod_int
    init_fsk_demod_int(FSK_RTTY_45_BAUD_170Hz);       // <-- int - Version
#else
	init_fsk_demod_float(FSK_RTTY_45_BAUD_170Hz);       // <-- float - Version
#endif

    while (1)
    {
		int handled_event = 0;            // Flag, um zu erkennen, ob etwas zu tun war (Tastendruck oder empfangenes Zeichen)
        int key = read_key();
        if (key != -1)
        {
			handled_event = 1;              // eine Taste wurde gedrückt
            switch (key)
            {
                case KEY_PGUP:
                    modus = (modus % 9) + 1;
                    setmodus(modus);
                    break;

                case KEY_PGDN:
                    modus = (modus == 1) ? 9 : modus - 1;
                    setmodus(modus);
                    break;

                case '\b':
                    txbuf_backspace();
                    printf("\b \b");
                    break;

                case '\r':
                    txbuf_enter();
                    printf("\n");
                    break;

                default:
                    txbuf_put((char)key);
                    printf("%c", key);
                    break;
            }
        }

        unsigned char value;
        if (readbuf(&value))                // ins FSK RX - Fenster jedes empfangene Zeichen sofort ausgeben
        {
			handled_event = 1;              // ein Zeichen wurde empfangen
            printf_rx("%c", value);  // Sonderzeichen direkt ausgeben, ohne UTF8-Wandlung
        }

        const char* packet;
		if (ax25_packet_get(&packet))           // ins FSK PACKET - Fenster fehlerfrei empfangene Packete ausgeben
        {
            printf_pkt("%s", packet);
            ax25_packet_release();
        }

        if (!handled_event)
        {
			Sleep(1);                           // CPU-Last reduzieren, wenn gerade nichts zu tun ist (keine Tasteneingabe und kein empfangenes Zeichen)
        }

        if (txbuf_ready())
        {
            const char* msg = txbuf_getline();
			printf("TX: %s\n", msg);
            //transmit_message(msg);
            txbuf_clear();
        }

    }
}

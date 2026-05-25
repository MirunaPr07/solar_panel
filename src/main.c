/*
 asocierea ldr urilor cu pinii din microcontroller:
 -pe PD6 => semnalul catre servomotor
 -PC2 => LDR1 in stanga (cu ADC2)
 -PC1 => LDR2 in stanga mijl.
 -PC0 => LDR3 in dreapta mijl.
 -PC3 => LDR4 in dreapta
 */

#include <avr/io.h>
#include <avr/interrupt.h>
#include <util/delay.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdio.h>

// frecv cpu ului la 16MHz:
#ifndef F_CPU
#define F_CPU 16000000UL
#endif

// pt teste / debugging:
#define INVERT_DIRECTION 0

// pentru modulul meu KY-018, logica e inversata
// primesc mai multa lumina => valoarea adc returnata va fi mai mica
// asadar, prin variabila asta schimb logica pt debug: aleg dc voi scala valorile adc local
// ca fiind raw - raw_min sau raw_max - raw
#define KY018_LIGHT_DECREASES_ADC 1 // 1 inseamna ca fol raw_max - raw

// la mine in cod, 2000, 3000 si 4000 sunt val de timer, dar timer ul are un pas de 0.5 us
// desi servomotorul va primi impulsuri de lungimi 1, 1.5, 2 ms trebuie sa transform asta in pasi
// de asta am nevoie de transformarile astea in 2000, 3000, 4000 (valori pt Timer1)
#define SERVO_MIN 2000u // impuls de 1.0 ms => tinta pt pozitia dreapta
#define SERVO_MID 3000u // 1.5 ms => centru
#define SERVO_MAX 4000u // 2ms => dreapta

#define SPEED_GAIN 18.0f // sensibilitatea miscarii
// dc in urma calc facut, reiese ca ar tb sa ma misc cu o vit f mica, zic: misca te macar cu viteza asta
#define MIN_SPEED 0.8f
// misca te max cu vit asta:
#define MAX_SPEED 45.0f

// prag dupa care consid ca lumina e centrata:
#define DEADBAND_CENTER 0.12f

// modul de cautare
// astept 75 de cicluri = 1.5s dc nu am dif mari intre senzori, inainte sa incep sa caut st/dr:
#define SEARCH_DELAY_CYCLES 75 
// viteza in modul de cautare:
#define SWEEP_SPEED 1.5f

// nr de adc uri citite pt a calcula media:
#define ADC_SAMPLES 32

// pragul minim pt diferenta dintre adc urile senzorilor, de la care consider ca exista o diferenta intre ei:
#define LDR_MIN_SPREAD 2u

// canale ADC pt fiecare LDR (PCx = ADCx pe ATmega328P)
#define LDR1_CH 2 // PC2 / ADC2 - stanga
#define LDR2_CH 1 // PC1 / ADC1 - mijl stanga
#define LDR3_CH 0 // PC0 / ADC0 - mijl dreapta
#define LDR4_CH 3 // PC3 / ADC3 - dreapta

// coef pozitionali care imi descriu cat de departe e fiecare LDR fata de centrul de masa
#define W1 (-3)
#define W2 (-1)
#define W3 (1)
#define W4 (3)

// g_pulse decide lg impulsului pe care il primeste servomotorul
static volatile uint16_t g_pulse = SERVO_MID;

// PD1 / TX = pinul prin care microcontroller ul meu trimite date
static void uart_init(void) {
    // calculul vitezei:
    UBRR0H = 0;
    UBRR0L = 103; // 9600 baud la 16 MHz => UBRR = 103
    UCSR0B = (1 << TXEN0); // activ. trimiterea de date pe TX
    UCSR0C = (1 << UCSZ01) | (1 << UCSZ00);  // 8N1 format, ca in lab
}

static void uart_putc(char c) {
    // stau pana cand pot trimite un caracter prin UART catre laptop
    while (!(UCSR0A & (1 << UDRE0)));
    UDR0 = c;
}

static void uart_puts(const char *s) {
    while (*s) {
        uart_putc(*s);
        s++;
    }
}

static void uart_print_u16(uint16_t val)
{
    char buf[8];
    sprintf(buf, "%u", val); // transf in text
    uart_puts(buf);
}

static void uart_print_float(float val, uint8_t decimals)
{
    char buf[12];
    dtostrf(val, 6, decimals, buf);
    uart_puts(buf);
}

// functiile ISR:

// asta e la intreruperea de la inceputul perioadei de 20ms:
ISR(TIMER1_OVF_vect) {
    PORTD |= (1 << PD6);
    OCR1A = g_pulse; // ii spun timer ului de cat sa fie impulsul
}

// pt intreruperea care are loc in mom in care s a terminat durata impulsului:
ISR(TIMER1_COMPA_vect) {
    PORTD &= ~(1 << PD6);
}

static void adc_init(void) {
    ADMUX = (1 << REFS0); // setez referinta adc ului (la mine cei 5V de pe microcontroller), AVcc
    // dau enable la ADC si setez viteza
    // 16 MHz / 128 = 125 kHz
    // ADPS2, ADPS1, ADPS0 seteaza prescaler-ul 128, pt ca ADC ul nu poate merge la cei 16MHz ai placutei
    ADCSRA = (1 << ADEN) |
             (1 << ADPS2) | (1 << ADPS1) | (1 << ADPS0);
    // dezactivez partea digitala a pinilor PC0, .., PC3, pe care am pusi senzorii
    // nu mai am zgomot, am citirea mai curata, etc..
    DIDR0 = (1 << ADC0D) | (1 << ADC1D) | (1 << ADC2D) | (1 << ADC3D);
}

static uint16_t adc_read(uint8_t channel) {
    // specific in registrul ADMUX si de pe ce canal vreau sa citesc
    ADMUX = (ADMUX & 0xF0) | (channel & 0x07);
    // dupa ce am schimbat canalul ADC, astept putin ca sa se stabilizeze
    _delay_us(20);
    // ignor prima citire dupa schimbarea canalului (poate fi instabila)
    ADCSRA |= (1 << ADSC);
    while (ADCSRA & (1 << ADSC));
    // abia asta e conversia efectiv:
    ADCSRA |= (1 << ADSC); // pornesc conversia ADC
    while (ADCSRA & (1 << ADSC)); // astept terminarea conversiei (pana cand bit ul ADSC devine 0)
    // acum am in ADC valoarea calculata prin transformarea facuta:
    return ADC;
}

// pt o valoare samples pe care o dau functiei ca param, de obicei 32,
// voi calcula media primelor samples valori returnate de transformarea ADC
static uint16_t adc_read_avg(uint8_t channel, uint8_t samples)
{
    uint32_t sum = 0;
    for (uint8_t i = 0; i <= samples - 1; i++)
        sum += adc_read(channel);
    return (uint16_t)(sum / samples); // ADC ul mediu pe canalul ala
}

static void timer1_init(void) {
    // prin bitii WGM setez modul timer ului: mod 14
    // mod 14 = specific ca Timer ul sa numere de la 0 pana la valoarea lui ICR1
    // prin CS11 setez prescaler 8, 16MHz / 8 = 2MHz
    // deci pt timer, 1 pas = 0.5us
    TCCR1A = (1 << WGM11);
    TCCR1B = (1 << WGM13) | (1 << WGM12) | (1 << CS11);
    ICR1 = 39999;
    // ii spun cand sa mi se declanseze intreruperea:
    OCR1A = SERVO_MID;
    // activez cele 2 tipuri de intrerupere:
    // cea pentru cand ajung la inceputul unie noi perioade, si cea cand ajung sa fac nr de pasi
    // coresp. valorii din OCR1A
    TIMSK1 = (1 << TOIE1) | (1 << OCIE1A);
}

static void gpio_init(void) {
    // PD6 e iesire pt servomotor:
    DDRD |= (1 << PD6); 
    PORTD &= ~(1 << PD6);

    // PC0, PC1, PC2, PC3 sunt intrari, si nu au pull up ul intern activat, ca sa nu mi infl. val.
    DDRC &= ~((1 << PC0) | (1 << PC1) | (1 << PC2) | (1 << PC3));
    PORTC &= ~((1 << PC0) | (1 << PC1) | (1 << PC2) | (1 << PC3));
}

// functia asta face trecerea de la valorile raw ADC primite pentru fiecare senzor la scoruri de lumina
static void ldr_make_light_scores(uint16_t raw1, uint16_t raw2,
                                  uint16_t raw3, uint16_t raw4,
                                  uint16_t *ldr1, uint16_t *ldr2,
                                  uint16_t *ldr3, uint16_t *ldr4,
                                  uint16_t *spread_out) {
    // scor de lumina = cat de multa influenta are valoarea pt un senzor in miscare
    uint16_t raw_min = raw1;
    uint16_t raw_max = raw1;
    if (raw2 < raw_min)
        raw_min = raw2;
    if (raw3 < raw_min)
        raw_min = raw3;
    if (raw4 < raw_min)
        raw_min = raw4;

    if (raw2 > raw_max)
        raw_max = raw2;
    if (raw3 > raw_max)
        raw_max = raw3;
    if (raw4 > raw_max)
        raw_max = raw4;

    uint16_t spread;
    spread = raw_max - raw_min;
    *spread_out = spread;
    if (spread < LDR_MIN_SPREAD) { // nu e cazul sa ma misc
        *ldr1 = 0;
        *ldr2 = 0;
        *ldr3 = 0;
        *ldr4 = 0;
        return;
    }
// scalarea scorurilor de lumina in functie de valorile ADC
#if KY018_LIGHT_DECREASES_ADC
    // aici intru pe cazul meu <=> lumina mai intensa = valoare ADC mai mica
    *ldr1 = raw_max - raw1;
    *ldr2 = raw_max - raw2;
    *ldr3 = raw_max - raw3;
    *ldr4 = raw_max - raw4;
#else
    // cum ar fi trebuit sa fie in mod normal, doar scalat la cele 4 valori, fara sa inversez logica
    *ldr1 = raw1 - raw_min;
    *ldr2 = raw2 - raw_min;
    *ldr3 = raw3 - raw_min;
    *ldr4 = raw4 - raw_min;
#endif
}

int main(void)
{
    gpio_init();
    adc_init();
    uart_init();
    timer1_init();
    sei();
    _delay_ms(500); // astept putin ca sistemul sa se stabilizeze
    uart_puts("\r\n=== 4-LDR Light Tracker, KY-018 mode ===\r\n");
    uart_puts("Conectare modul: S->ADC, +->VCC, -->GND.\r\n");
    uart_puts("Debugging: RAW = valoarea ADC, LUM = scor folosit pentru lanterna.\r\n\r\n");

    float servo_pos = (float)SERVO_MID;
    // pt modul de cautare:
    int8_t sweep_dir = 1; // 1 = caut spre dreapta, -1 = caut spre stanga
    // nr de cicluri de cand nu am mai gasit o directie a luminii
    uint16_t idle_cnt = 0; // dc a trecut prea mult timp, intru in modul search

    while (1) {
        // citesc valorile raw de la LDR uri (mediile):
        uint16_t raw1 = adc_read_avg(LDR1_CH, ADC_SAMPLES); // stanga
        uint16_t raw2 = adc_read_avg(LDR2_CH, ADC_SAMPLES); // stanga mijl
        uint16_t raw3 = adc_read_avg(LDR3_CH, ADC_SAMPLES); // dreapta mijl
        uint16_t raw4 = adc_read_avg(LDR4_CH, ADC_SAMPLES); // dreapta
        // transf valorile raw in scoruri de lumina
        uint16_t ldr1, ldr2, ldr3, ldr4, spread;
        ldr_make_light_scores(raw1, raw2, raw3, raw4, &ldr1, &ldr2, &ldr3, &ldr4, &spread);

        // calculez centrul de masa ponderat in functie de scorurile de lumina
        // coeficienti: LDR1=-3, LDR2=-1, LDR3=+1, LDR4=+3
        int32_t weighted = (int32_t)W1 * ldr1 + (int32_t)W2 * ldr2 + (int32_t)W3 * ldr3 + (int32_t)W4 * ldr4;
        uint32_t total = (uint32_t)ldr1 + ldr2 + ldr3 + ldr4;
        // center > 0 -> lumina spre dreapta
        // center < 0 -> lumina spre stanga
        float center = (total > 0) ? ((float)weighted / (float)total) : 0.0f;

#if INVERT_DIRECTION
        center = -center;
#endif

        float abs_center = (center < 0.0f) ? -center : center;
        // debug: afisez valorile la fiecare ~500 ms
        static uint8_t dbg_cnt = 0;
        // afisez doar odata la 25 de cicluri, de control:
        if (++dbg_cnt >= 25) {
            dbg_cnt = 0;
            uart_puts("RAW ");
            uart_print_u16(raw1); uart_puts(" ");
            uart_print_u16(raw2); uart_puts(" ");
            uart_print_u16(raw3); uart_puts(" ");
            uart_print_u16(raw4); uart_puts(" | LUM ");
            uart_print_u16(ldr1); uart_puts(" ");
            uart_print_u16(ldr2); uart_puts(" ");
            uart_print_u16(ldr3); uart_puts(" ");
            uart_print_u16(ldr4); uart_puts(" | SPR=");
            uart_print_u16(spread);
            uart_puts(" | CTR=");
            uart_print_float(center, 2);
            uart_puts("\r\n");
        }
        // mod tracking:
        if (total > 0 && abs_center > DEADBAND_CENTER) { // daca are sens sa ma misc
            idle_cnt = 0;
            float speed = SPEED_GAIN * abs_center;
            if (speed < MIN_SPEED)
                speed = MIN_SPEED;
            if (speed > MAX_SPEED)
                speed = MAX_SPEED;
            if (center > 0.0f)
                servo_pos += speed; // ma misc spre dreapta
            else
                servo_pos -= speed; // ma misc spre stanga
        }
        else
        {
            idle_cnt++;
            if (idle_cnt > SEARCH_DELAY_CYCLES) { // intru in modul search
                servo_pos += (float)sweep_dir * SWEEP_SPEED;
                // cand mai am putin si ajung la limite, schimb sensul
                if (servo_pos >= (float)(SERVO_MAX - 20))
                    sweep_dir = -1;
                if (servo_pos <= (float)(SERVO_MIN + 20))
                    sweep_dir =  1;
            }
        }
        // limitari cand ajung la maxim/minim
        if (servo_pos < (float)SERVO_MIN) {
            servo_pos = (float)SERVO_MIN;
            sweep_dir = 1;
        }
        if (servo_pos > (float)SERVO_MAX) {
            servo_pos = (float)SERVO_MAX;
            sweep_dir = -1;
        }
        // ca sa nu am probleme de sincronizare:
        cli();
        // actualizez durata impulsului in functie de valoarea calc. pana aici:
        g_pulse = (uint16_t)servo_pos;
        sei();
        // repet bucla odata la 20ms
        _delay_ms(20);
    }
    return 0;
}
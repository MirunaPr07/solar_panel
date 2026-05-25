# panousolar — Firmware Tracker Solar

Firmware pentru ATmega328P care urmareste sursa de lumina cu 4 senzori LDR si misca un servomotor in directia ei.

---

## Structura codului

```
src/main.c
├── Initializari (gpio_init, adc_init, uart_init, timer1_init)
├── Drivere periferice (UART, ADC, Timer1)
├── ISR-uri Timer1 (generare semnal PWM servo)
├── Procesare senzori (ldr_make_light_scores)
└── Bucla principala — logica tracking + search
```

---

## Parametri configurabili

| Constanta | Valoare | Rol |
|---|---|---|
| `SERVO_MIN` | 2000 | Limita stanga a servomotorului (1.0 ms) |
| `SERVO_MID` | 3000 | Pozitie centrala (1.5 ms) |
| `SERVO_MAX` | 4000 | Limita dreapta (2.0 ms) |
| `SPEED_GAIN` | 18.0 | Cat de repede reactioneaza servo la diferenta de lumina |
| `MIN_SPEED` | 0.8 | Viteza minima de miscare (pasi/ciclu) |
| `MAX_SPEED` | 45.0 | Viteza maxima de miscare (pasi/ciclu) |
| `DEADBAND_CENTER` | 0.12 | Sub acest prag nu se misca nimic |
| `SEARCH_DELAY_CYCLES` | 75 | Cate cicluri asteapta inainte sa intre in modul cautare |
| `SWEEP_SPEED` | 1.5 | Viteza de baleiaj in modul cautare |
| `ADC_SAMPLES` | 32 | Cate citiri ADC se fac pentru a calcula media |
| `LDR_MIN_SPREAD` | 2 | Diferenta minima intre senzori ca sa fie luata in calcul |
| `KY018_LIGHT_DECREASES_ADC` | 1 | Inverseaza logica (lumina mai multa => ADC mai mic) |
| `INVERT_DIRECTION` | 0 | Inverseaza directia de miscare, util la debug |

---

## Module

### UART

Trimite date spre laptop la 9600 baud, 8N1, doar TX.

- `uart_init()` — seteaza viteza si formatul
- `uart_puts(s)` — trimite un sir de caractere
- `uart_print_u16(val)` — afiseaza un numar intreg
- `uart_print_float(val, dec)` — afiseaza un float cu `dec` zecimale

Ce apare in serial la fiecare ~500 ms:
```
RAW <r1> <r2> <r3> <r4> | LUM <l1> <l2> <l3> <l4> | SPR=<spread> | CTR=<center>
```

---

### ADC

- `adc_init()` — referinta AVcc, prescaler 128, dezactiveaza intrari digitale pe pinii folositi
- `adc_read(ch)` — citeste un canal; ignora prima conversie dupa schimbarea canalului
- `adc_read_avg(ch, n)` — returneaza media a `n` citiri consecutive

---

### Timer1 — PWM Servo

Fast PWM modul 14, prescaler 8, 1 pas = 0.5 µs, perioada 20 ms.

Semnalul e generat in cele doua ISR-uri:

```c
ISR(TIMER1_OVF_vect)   → PD6 = HIGH, seteaza OCR1A = g_pulse
ISR(TIMER1_COMPA_vect) → PD6 = LOW
```

`g_pulse` e scrisa cu `cli/sei` in jurul ei ca sa nu se corupă pe jumatate.

---

### Procesare senzori (`ldr_make_light_scores`)

Transforma valorile ADC brute in scoruri de lumina:

1. Gaseste minimul si maximul dintre cei 4 senzori.
2. Daca diferenta e mai mica decat `LDR_MIN_SPREAD` => toti scorii = 0, nu merita sa ne miscam.
3. Cu `KY018_LIGHT_DECREASES_ADC = 1`: `scor_i = raw_max - raw_i` (logica inversata pentru KY-018).

---

### Cum decide unde sa se miste

Calculeaza un centru de greutate cu coeficienti W = {-3, -1, +1, +3}:

```
weighted = W1*ldr1 + W2*ldr2 + W3*ldr3 + W4*ldr4
center   = weighted / (ldr1 + ldr2 + ldr3 + ldr4)
```

`center` pozitiv => lumina e spre dreapta, negativ => spre stanga.

**Tracking** — cand `|center| > DEADBAND_CENTER`:

```
speed     = clamp(SPEED_GAIN * |center|, MIN_SPEED, MAX_SPEED)
servo_pos += speed  (sau -= daca e spre stanga)
```

**Search** — cand nu gaseste lumina suficient de mult timp:

Servo se misca stanga-dreapta cu `SWEEP_SPEED` si isi schimba directia cand ajunge la capete.

---

## Flux de executie

```
main()
 ├─ Initializari + sei()
 └─ loop (20 ms/ciclu)
     ├─ citeste ADC pe 4 canale (media 32 esantioane)
     ├─ calculeaza scoruri lumina + spread
     ├─ calculeaza center
     ├─ [tracking] misca servo spre lumina
     │   sau
     │   [search]  baleaza stanga-dreapta
     ├─ limiteaza servo_pos intre SERVO_MIN si SERVO_MAX
     ├─ cli(); g_pulse = servo_pos; sei()
     └─ _delay_ms(20)
```

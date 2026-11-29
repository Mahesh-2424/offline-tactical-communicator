// register_demos.ino - standalone syllabus demo for the Arduino UNO (ATmega328P) or the Mega 2560 (ATmega2560)
// Everything below is done with registers, NOT with Arduino library calls:
//   USART0  : 9600 baud text output           Timer1 : 1 s interrupt toggles the LED (Mega: built-in LED on pin 13; Uno: LED + 330 ohm from pin 8 to GND)
//   ADC0    : reads pin A0 (touch a jumper from A0 to 3.3 V, 5 V or GND to see it change)     INT0   : button on pin 2 (Uno) or pin 21 (Mega) to GND counts presses
//   SPI     : loop-back test, wire MOSI to MISO with one jumper (Uno: pin 11 to pin 12;  Mega: pin 51 to pin 50)
// Open Serial Monitor at 9600 baud. Do NOT use Serial.print() in this sketch.

#include <avr/io.h>
#include <avr/interrupt.h>

// Pins that differ between the two boards (the register NAMES are the same).
#if defined(__AVR_ATmega328P__)                   // Arduino Uno
  #define LED_BIT     PB0                         // pin 8 (pin 13 is also the SPI clock on the Uno, so it cannot blink here)
  #define INT_DDR     DDRD
  #define INT_PORT    PORTD
  #define INT_BIT     PD2                         // pin 2
  #define SPI_OUT     ((1 << PB3) | (1 << PB5) | (1 << PB2))   // MOSI 11, SCK 13, SS 10 outputs; MISO 12 input
  #define LOOP_HINT   "something else (jumper 11-12 missing?)"
#else                                             // Arduino Mega 2560
  #define LED_BIT     PB7                         // pin 13, the built-in LED
  #define INT_DDR     DDRD
  #define INT_PORT    PORTD
  #define INT_BIT     PD0                         // pin 21
  #define SPI_OUT     ((1 << PB2) | (1 << PB1) | (1 << PB0))   // MOSI 51, SCK 52, SS 53 outputs; MISO 50 input
  #define LOOP_HINT   "something else (jumper 51-50 missing?)"
#endif

// ---------- USART0 ----------
// UBRR = F_CPU / (16 * baud) - 1 = 16000000 / (16 * 9600) - 1 = 103.17 -> 103
static void usart_init() {
  UBRR0H = 0; UBRR0L = 103;
  UCSR0B = (1 << TXEN0);                         // transmitter on
  UCSR0C = (1 << UCSZ01) | (1 << UCSZ00);        // 8 data bits, no parity, 1 stop bit
}
static void usart_tx(char c) { while (!(UCSR0A & (1 << UDRE0))) { } UDR0 = c; }
static void usart_str(const char* s) { while (*s) usart_tx(*s++); }
static void usart_u16(uint16_t v) {
  char b[6]; uint8_t i = 0;
  if (v == 0) { usart_tx('0'); return; }
  while (v) { b[i++] = '0' + v % 10; v /= 10; }
  while (i) usart_tx(b[--i]);
}

// ---------- Timer1, CTC, 1 second ----------
// 16 MHz / 1024 = 15625 Hz -> 15625 counts = 1 s -> OCR1A = 15624
volatile uint8_t g_second = 0;
ISR(TIMER1_COMPA_vect) { g_second = 1; PINB |= (1 << LED_BIT); }   // writing 1 to PINx toggles the pin
static void timer1_init() {
  DDRB |= (1 << LED_BIT);
  TCCR1A = 0;
  TCCR1B = (1 << WGM12) | (1 << CS12) | (1 << CS10);   // CTC, prescaler 1024
  OCR1A = 15624;
  TIMSK1 = (1 << OCIE1A);
}

// ---------- INT0 (Uno: pin 2 = PD2, Mega: pin 21 = PD0) ----------
volatile uint16_t g_presses = 0;
ISR(INT0_vect) { g_presses++; }
static void int0_init() {
  INT_DDR  &= ~(1 << INT_BIT);
  INT_PORT |=  (1 << INT_BIT);                          // internal pull-up: button to GND reads LOW when pressed
  EICRA |=  (1 << ISC01);                        // ISC01=1, ISC00=0 -> falling edge
  EIMSK |=  (1 << INT0);
}

// ---------- ADC0 ----------
static void adc_init() { ADMUX = (1 << REFS0); ADCSRA = (1 << ADEN) | (1 << ADPS2) | (1 << ADPS1) | (1 << ADPS0); }
static uint16_t adc_read(uint8_t ch) {
  ADMUX = (1 << REFS0) | (ch & 7);
  ADCSRA |= (1 << ADSC);
  while (ADCSRA & (1 << ADSC)) { }
  return ADC;
}

// ---------- SPI master, mode 0, fosc/16 ----------
static void spi_init() {
  DDRB |= SPI_OUT;                               // MOSI, SCK, SS as outputs; MISO input (pins differ per board, see top)
  SPCR = (1 << SPE) | (1 << MSTR) | (1 << SPR0);
}
static uint8_t spi_xfer(uint8_t d) { SPDR = d; while (!(SPSR & (1 << SPIF))) { } return SPDR; }

void setup() {
  usart_init(); timer1_init(); int0_init(); adc_init(); spi_init();
  sei();
  usart_str("\r\nRegister-level demo started\r\n");
}

void loop() {
  if (g_second) {                                // set by the Timer1 ISR once per second
    g_second = 0;
    usart_str("ADC0="); usart_u16(adc_read(0));
    usart_str("  presses="); usart_u16(g_presses);
    uint8_t back = spi_xfer(0x5A);
    usart_str("  SPI sent 0x5A, got ");
    usart_str(back == 0x5A ? "0x5A (loopback OK)" : LOOP_HINT);
    usart_str("\r\n");
  }
}

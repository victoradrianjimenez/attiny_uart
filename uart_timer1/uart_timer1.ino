// =======================================================
// Software UART using Timer1 in CTC mode
// RX: Pin Change Interrupt + Compare Match B
// TX: Compare Match A
//
// Format: 8N1 (1 start, 8 data, 1 stop)
//
// Designed for ATTiny85, F_CPU = 8 MHz
// =======================================================

#include <avr/interrupt.h>
#include <avr/io.h>

// Bit masks for UART pins
#define UART1_RX_MASK (1 << PB0)
#define UART1_TX_MASK (1 << PB1)

// Size of the ring buffer (MUST be power of 2)
#define UART1_RX_BUFFER_SIZE (8)

typedef enum {
    BAUD_RATE_2400=0,
    BAUD_RATE_4800,
    BAUD_RATE_9600,
    BAUD_RATE_14400,
    BAUD_RATE_19200
} baud_rate_t;

// Timer0 configuration for UART implementation
#define UART1_PRESCALER_2400 ((1 << CTC1) | (1 << CS12) | (1 << CS10)) // 16
#define UART1_TOP_VALUE_2400 (207) // 8000000 / 16 / 2400 - 1 = 207,333333333
#define UART1_PRESCALER_4800 ((1 << CTC1) | (1 << CS12)) // 8
#define UART1_TOP_VALUE_4800 (207) // 8000000 / 8 / 4800 - 1 = 207,333333333
#define UART1_PRESCALER_9600 ((1 << CTC1) | (1 << CS11) | (1 << CS10)) // 4
#define UART1_TOP_VALUE_9600 (207) // 8000000 / 4 / 9600 - 1 = 207,333333333
#define UART1_PRESCALER_14400 ((1 << CTC1) | (1 << CS11) | (1 << CS10)) // 4
#define UART1_TOP_VALUE_14400 (138) // 8000000 / 8 / 14400 - 1 = 137,888888889
#define UART1_PRESCALER_19200 ((1 << CTC1) | (1 << CS11)) // 2
#define UART1_TOP_VALUE_19200 (207) // 8000000 / 2 / 19200 - 1 = 207,333333333

// Invalid value for empty buffer data
#define INVALID_BYTE_VALUE (0xFF)

// Check if UART is busy (RX or TX)
#define uart1_is_busy() (TIMSK & ((1 << OCIE1A) | (1 << OCIE1B)))

// Half bit time used to sample in the middle of the bit
static volatile uint8_t uart1_half_top_value = 0;

// Circular buffer pointers
static volatile uint8_t uart1_rx_tail = 0;
static volatile uint8_t uart1_rx_head = 0;

// RX data buffer
static uint8_t uart1_rx_buffer[UART1_RX_BUFFER_SIZE];

// RX state machine variables
static uint8_t uart1_rx_bit_count = 9;
static uint8_t uart1_rx_byte = 0;

// TX state machine variables
static uint8_t uart1_tx_bit_count = 9;
static volatile union {
    uint16_t u16;
    uint8_t u8[2];
} uart1_tx_data = {.u16 = 0}; // // holds full TX frame (start + data + stop bits)

// Set the baud rate
void set_baud_rate(baud_rate_t b){
    switch (b){
    case BAUD_RATE_2400:
        TCCR1 = UART1_PRESCALER_2400;
        OCR1A = OCR1C = UART1_TOP_VALUE_2400;
        uart1_half_top_value = UART1_TOP_VALUE_2400 >> 1;
        break;
    case BAUD_RATE_4800:
        TCCR1 = UART1_PRESCALER_4800;
        OCR1A = OCR1C = UART1_TOP_VALUE_4800;
        uart1_half_top_value = UART1_TOP_VALUE_4800 >> 1;
        break;
    case BAUD_RATE_9600:
        TCCR1 = UART1_PRESCALER_9600;
        OCR1A = OCR1C = UART1_TOP_VALUE_9600;
        uart1_half_top_value = UART1_TOP_VALUE_9600 >> 1;
        break;
    case BAUD_RATE_14400:
        TCCR1 = UART1_PRESCALER_14400;
        OCR1A = OCR1C = UART1_TOP_VALUE_14400; 
        uart1_half_top_value = UART1_TOP_VALUE_14400 >> 1;
        break;
    case BAUD_RATE_19200:
        TCCR1 = UART1_PRESCALER_19200;
        OCR1A = OCR1C = UART1_TOP_VALUE_19200;
        uart1_half_top_value = UART1_TOP_VALUE_19200 >> 1;
        break;
    default:
        TCCR1 = UART1_PRESCALER_9600;
        OCR1A = OCR1C = UART1_TOP_VALUE_9600;
        uart1_half_top_value = UART1_TOP_VALUE_9600 >> 1;
        break;
    }
}

// Initialize the soft UART.
void uart1_init(baud_rate_t b) {
    // Configure UART0_TX as output
    DDRB |= UART1_TX_MASK;
    PORTB |= UART1_TX_MASK; // Idle state is HIGH (UART idle)
    // Configure UART0_RX as input
    DDRB &= ~UART1_RX_MASK; 
    PORTB |= UART1_RX_MASK; // Enable internal pull-up resistor
    // Configure and start Timer0
    set_baud_rate(b);
    // Enable pin change interrupt on RX pin
    GIMSK |= (1 << PCIE); // Enable pin change interrupt
    PCMSK |= UART1_RX_MASK; // Enable pin change interrupt for RX
    sei(); // Enable global interrupts
}

// Detect start bit (falling edge on RX line)
ISR(PCINT0_vect) {
    // Ignore rising edge
    if (PINB & UART1_RX_MASK) return;
    // Schedule first sample at half bit time
    uint8_t tcnt = TCNT1;
    OCR1B = (tcnt >= uart1_half_top_value) ? tcnt - uart1_half_top_value : tcnt + uart1_half_top_value;
    // Enable RX sampling interrupt
    TIFR |= (1 << OCF1B);
    TIMSK |= (1 << OCIE1B);
    // Disable pin change interrupt during reception
    GIMSK &= ~(1 << PCIE);
}

// Samples incoming UART bits
ISR(TIMER1_COMPB_vect) {
    // Reading start bit + 8 data bits
    if (uart1_rx_bit_count){
        uart1_rx_byte = (PINB & UART1_RX_MASK) ? (uart1_rx_byte >> 1) | 0x80 : (uart1_rx_byte >> 1);
        uart1_rx_bit_count--;
        return;
    }
    // Stop bit validation
    if (PINB & UART1_RX_MASK){
        // Store byte if buffer not full
        uint8_t pos = uart1_rx_head;
        uint8_t next = (pos + 1) & (UART1_RX_BUFFER_SIZE - 1);
        if (next != uart1_rx_tail){
            uart1_rx_buffer[pos] = uart1_rx_byte;
            uart1_rx_head = next;
        }
    }
    // Prepare for next frame
    uart1_rx_bit_count = 9;
    // Re-enable start detection
    GIFR |= (1 << PCIF);
    GIMSK |= (1 << PCIE);
    // Disable sampling interrupt
    TIMSK &= ~(1 << OCIE1B);
}

// Transmits UART bits
ISR(TIMER1_COMPA_vect) {
     // Output current bit
    if (uart1_tx_data.u8[0] & 1)
        PORTB |= UART1_TX_MASK;
    else
        PORTB &= ~UART1_TX_MASK;
    // Shift to next bit
    if (uart1_tx_bit_count){
        uart1_tx_data.u16 >>= 1;
        uart1_tx_bit_count--;
        return;
    }
    // Transmission finished
    uart1_tx_bit_count = 9;
    TIMSK &= ~(1 << OCIE1A);
}

// Sends one byte
void uart1_send(uint8_t d){
    // Wait while UART is busy
    while(uart1_is_busy());
    // Prepare frame: start + data + stop
    uart1_tx_data.u8[0] = d;
    uart1_tx_data.u8[1] = 0xFF;
    uart1_tx_data.u16 <<= 1;
    // Start transmission (enable timer interruptions)
    TIFR |= (1 << OCF1A);
    cli();
    TIMSK |= (1 << OCIE1A);
    sei();
}

// Get the number of available bytes.
uint8_t uart1_available() {
    return (uart1_rx_head - uart1_rx_tail) & (UART1_RX_BUFFER_SIZE - 1);
}

// Empty the RX buffer
void uart1_empty() {
    uart1_rx_tail = uart1_rx_head;
}

// Read next byte
uint8_t uart1_read() {
    if (uart1_rx_tail == uart1_rx_head) return INVALID_BYTE_VALUE;
    uint8_t x = uart1_rx_buffer[uart1_rx_tail];
    uart1_rx_tail = (uart1_rx_tail + 1) & (UART1_RX_BUFFER_SIZE - 1);
    return x;
}

// Ping-Pong example
int main() {
    uart1_init(BAUD_RATE_9600);
    uint8_t b;
    while (1) {
        if (uart1_available()){
            b = uart1_read(); 
            //_delay_ms(1);
            uart1_send(b);
        }
    }
}

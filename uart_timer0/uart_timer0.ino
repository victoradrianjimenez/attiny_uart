// =======================================================
// Software UART using Timer0 in CTC mode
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
#define UART0_RX_MASK (1 << PB0)
#define UART0_TX_MASK (1 << PB1)

// Size of the ring buffer (MUST be power of 2)
#define UART0_RX_BUFFER_SIZE (8)

typedef enum {
    BAUD_RATE_2400=0,
    BAUD_RATE_4800,
    BAUD_RATE_9600,
    BAUD_RATE_14400,
    BAUD_RATE_19200
} baud_rate_t;

// Timer0 configuration for UART implementation
#define UART0_PRESCALER_2400 ((1 << CS01) | (1 << CS00)) // 64
#define UART0_TOP_VALUE_2400 (51) // 8000000 / 8 / 4800 - 1 = 51,0833
#define UART0_PRESCALER_4800 (1 << CS01) // 8
#define UART0_TOP_VALUE_4800 (207) // 8000000 / 8 / 4800 - 1 = 207,3333
#define UART0_PRESCALER_9600 (1 << CS01) // 8
#define UART0_TOP_VALUE_9600 (103) // 8000000 / 8 / 9600 - 1 = 103,1667
#define UART0_PRESCALER_14400 (1 << CS01) // 8
#define UART0_TOP_VALUE_14400 (68) // 8000000 / 8 / 14400 - 1 = 68,4444
#define UART0_PRESCALER_19200 (1 << CS01) // 8
#define UART0_TOP_VALUE_19200 (51) // 8000000 / 8 / 19200 - 1 = 51,0833

// Invalid value for empty buffer data
#define INVALID_BYTE_VALUE (0xFF)

// Check if UART is busy (RX or TX)
#define uart0_is_busy() (TIMSK & ((1 << OCIE0A) | (1 << OCIE0B)))

// Half bit time used to sample in the middle of the bit
static volatile uint8_t half_top_value = 0;

// Circular buffer pointers
static volatile uint8_t uart0_rx_tail = 0;
static volatile uint8_t uart0_rx_head = 0;

// RX data buffer
static uint8_t uart0_rx_buffer[UART0_RX_BUFFER_SIZE];

// RX state machine variables
static uint8_t uart0_rx_bit_count = 9;
static uint8_t uart0_rx_byte = 0;

// TX state machine variables
static uint8_t uart0_tx_bit_count = 9;
static volatile union {
    uint16_t u16;
    uint8_t u8[2];
} uart0_tx_data = {.u16 = 0}; // // holds full TX frame (start + data + stop bits)

// Set the baud rate
void set_baud_rate(baud_rate_t b){
    switch (b){
    case BAUD_RATE_2400:
        TCCR0B = UART0_PRESCALER_2400;
        OCR0A = UART0_TOP_VALUE_2400;
        half_top_value = UART0_TOP_VALUE_2400 >> 1;
        break;
    case BAUD_RATE_4800:
        TCCR0B = UART0_PRESCALER_4800;
        OCR0A = UART0_TOP_VALUE_4800;
        half_top_value = UART0_TOP_VALUE_4800 >> 1;
        break;
    case BAUD_RATE_9600:
        TCCR0B = UART0_PRESCALER_9600;
        OCR0A = UART0_TOP_VALUE_9600;
        half_top_value = UART0_TOP_VALUE_9600 >> 1;
        break;
    case BAUD_RATE_14400:
        TCCR0B = UART0_PRESCALER_14400;
        OCR0A = UART0_TOP_VALUE_14400; 
        half_top_value = UART0_TOP_VALUE_14400 >> 1;
        break;
    case BAUD_RATE_19200:
        TCCR0B = UART0_PRESCALER_19200;
        OCR0A = UART0_TOP_VALUE_19200;
        half_top_value = UART0_TOP_VALUE_19200 >> 1;
        break;
    default:
        TCCR0B = UART0_PRESCALER_9600;
        OCR0A = UART0_TOP_VALUE_9600;
        half_top_value = UART0_TOP_VALUE_9600 >> 1;
        break;
    }
}

// Initialize the soft UART.
void uart0_init(baud_rate_t b) {
    // Configure UART0_TX as output
    DDRB |= UART0_TX_MASK;
    PORTB |= UART0_TX_MASK; // Idle state is HIGH (UART idle)
    // Configure UART0_RX as input
    DDRB &= ~UART0_RX_MASK; 
    PORTB |= UART0_RX_MASK; // Enable internal pull-up resistor
    // Configure and start Timer0
    TCCR0A = (1 << WGM01); // CTC mode, normal port operation
    set_baud_rate(b);
    // Enable pin change interrupt on RX pin
    GIMSK |= (1 << PCIE); // Enable pin change interrupt
    PCMSK |= UART0_RX_MASK; // Enable pin change interrupt for RX
    sei(); // Enable global interrupts
}

// Detect start bit (falling edge on RX line)
ISR(PCINT0_vect) {
    // Ignore rising edge
    if (PINB & UART0_RX_MASK) return;
    // Schedule first sample at half bit time
    uint8_t tcnt = TCNT0;
    OCR0B = (tcnt >= half_top_value) ? tcnt - half_top_value : tcnt + half_top_value;
    // Enable RX sampling interrupt
    TIFR |= (1 << OCF0B);
    TIMSK |= (1 << OCIE0B);
    // Disable pin change interrupt during reception
    GIMSK &= ~(1 << PCIE);
}

// Samples incoming UART bits
ISR(TIMER0_COMPB_vect) {
    // Reading start bit + 8 data bits
    if (uart0_rx_bit_count){
        uart0_rx_byte = (PINB & UART0_RX_MASK) ? (uart0_rx_byte >> 1) | 0x80 : (uart0_rx_byte >> 1);
        uart0_rx_bit_count--;
        return;
    }
    // Stop bit validation
    if (PINB & UART0_RX_MASK){
        // Store byte if buffer not full
        uint8_t pos = uart0_rx_head;
        uint8_t next = (pos + 1) & (UART0_RX_BUFFER_SIZE - 1);
        if (next != uart0_rx_tail){
            uart0_rx_buffer[pos] = uart0_rx_byte;
            uart0_rx_head = next;
        }
    }
    // Prepare for next frame
    uart0_rx_bit_count = 9;
    // Re-enable start detection
    GIFR |= (1 << PCIF);
    GIMSK |= (1 << PCIE);
    // Disable sampling interrupt
    TIMSK &= ~(1 << OCIE0B);
}

// Transmits UART bits
ISR(TIMER0_COMPA_vect) {
     // Output current bit
    if (uart0_tx_data.u8[0] & 1)
        PORTB |= UART0_TX_MASK;
    else
        PORTB &= ~UART0_TX_MASK;
    // Shift to next bit
    if (uart0_tx_bit_count){
        uart0_tx_data.u16 >>= 1;
        uart0_tx_bit_count--;
        return;
    }
    // Transmission finished
    uart0_tx_bit_count = 9;
    TIMSK &= ~(1 << OCIE0A);
}

// Sends one byte
void uart0_send(uint8_t d){
    // Wait while UART is busy
    while(uart0_is_busy());
    // Prepare frame: start + data + stop
    uart0_tx_data.u8[0] = d;
    uart0_tx_data.u8[1] = 0xFF;
    uart0_tx_data.u16 <<= 1;
    // Start transmission (enable timer interruptions)
    TIFR |= (1 << OCF0A);
    cli();
    TIMSK |= (1 << OCIE0A);
    sei();
}

// Get the number of available bytes.
uint8_t uart0_available() {
    return (uart0_rx_head - uart0_rx_tail) & (UART0_RX_BUFFER_SIZE - 1);
}

// Empty the RX buffer
void uart0_empty() {
    uart0_rx_tail = uart0_rx_head;
}

// Read next byte
uint8_t uart0_read() {
    if (uart0_rx_tail == uart0_rx_head) return INVALID_BYTE_VALUE;
    uint8_t x = uart0_rx_buffer[uart0_rx_tail];
    uart0_rx_tail = (uart0_rx_tail + 1) & (UART0_RX_BUFFER_SIZE - 1);
    return x;
}

// Ping-Pong example
int main() {
    uart0_init(BAUD_RATE_19200);
    uint8_t b;
    while (1) {
        if (uart0_available()){
            b = uart0_read(); 
            //_delay_ms(1);
            uart0_send(b);
        }
    }
}

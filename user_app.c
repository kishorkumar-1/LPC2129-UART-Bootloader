#include <LPC21xx.h>

#define LED_PIN (1 << 10)   // Example: P0.10

void delay_ms(unsigned int count) {
    T0PR=15000-1;
	  T0TCR=0x01;
	  while(T0TC<count);
	  T0TCR|=(1<<1);
	  T0TCR=0x00;
}

int main(void) {
    IODIR0 |= LED_PIN;      // Configure LED pin as output

    while (1) {
        IOCLR0 = LED_PIN;   // LED ON
        delay_ms(500);
        IOSET0 = LED_PIN;   // LED OFF
        delay_ms(500);
    }
}

#include "tm4c123gh6pm.h"

void blinky(){
    if((GPIO_PORTF_DATA_R & 0x10) == 0){
        GPIO_PORTF_DATA_R &= ~0x04;
        GPIO_PORTF_DATA_R |= 0x02;
    }
    else {
        GPIO_PORTF_DATA_R &= ~0x02;
        GPIO_PORTF_DATA_R |= 0x06;
    }
}

// //int main(){
//     SYSCTL_RCGCGPIO_R |= 0x20;
//     while((SYSCTL_PRGPIO_R & SYSCTL_PRGPIO_R5) == 0){}

//     GPIO_PORTF_DIR_R |= 0x0E;
//     GPIO_PORTF_DEN_R |= 0x0E;

//     GPIO_PORTF_DIR_R &= ~0x10;
//     GPIO_PORTF_DEN_R |= 0x10;
//     GPIO_PORTF_PUR_R |= 0x10;

//     while(1){
//         blinky();
//     }

// }
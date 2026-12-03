#define F_CPU 1000000UL

#include <avr/io.h>
#include <util/delay.h>


/* =========================
   LEFT MOTOR
   PB0 = IN1
   PB1 = IN2
   ========================= */

void left_forward(void)
{
    PORTB |= (1 << PB0);
    PORTB &= ~(1 << PB1);
}

void left_stop(void)
{
    PORTB &= ~((1 << PB0) | (1 << PB1));
}


/* =========================
   RIGHT MOTOR
   PB2 = IN3
   PB3 = IN4
   ========================= */

void right_forward(void)
{
    PORTB |= (1 << PB2);
    PORTB &= ~(1 << PB3);
}

void right_stop(void)
{
    PORTB &= ~((1 << PB2) | (1 << PB3));
}


/* =========================
   BOTH MOTORS
   ========================= */

void forward(void)
{
    left_forward();
    right_forward();
}

void stop_car(void)
{
    left_stop();
    right_stop();
}


/* =========================
   MAIN
   ========================= */

int main(void)
{
    /*
        Sensors, LEFT → RIGHT:

        PA0  PA1  PA2  PA3  PA4

        WHITE = 1
        BLACK = 0
    */

    DDRA &= ~((1 << PA0) |
              (1 << PA1) |
              (1 << PA2) |
              (1 << PA3) |
              (1 << PA4));


    /*
        L298N:

        PB0/PB1 → LEFT motor
        PB2/PB3 → RIGHT motor
    */

    DDRB |= (1 << PB0) |
            (1 << PB1) |
            (1 << PB2) |
            (1 << PB3);


    stop_car();


    while (1)
    {
        unsigned char s0 = (PINA & (1 << PA0)) != 0;
        unsigned char s1 = (PINA & (1 << PA1)) != 0;
        unsigned char s2 = (PINA & (1 << PA2)) != 0;
        unsigned char s3 = (PINA & (1 << PA3)) != 0;
        unsigned char s4 = (PINA & (1 << PA4)) != 0;


        /*
           ============================
           FORWARD CONDITIONS
           ============================

           11111
           01110
           00100
        */

        if (s0 && s1 && s2 && s3 && s4)
        {
            forward();
        }
        else if (!s0 && s1 && s2 && s3 && !s4)
        {
            forward();
        }
        else if (!s0 && !s1 && s2 && !s3 && !s4)
        {
            forward();
        }


        /*
           ============================
           LEFT TURN
           ============================

           PA0 or PA1 detects white.

           LEFT motor  → STOP
           RIGHT motor → FORWARD
        */

        else if (s0 || s1)
        {
            left_stop();
            right_forward();
        }


        /*
           ============================
           RIGHT TURN
           ============================

           PA3 or PA4 detects white.

           LEFT motor  → FORWARD
           RIGHT motor → STOP
        */

        else if (s3 || s4)
        {
            left_forward();
            right_stop();
        }


        /*
           ============================
           NOTHING / ALL BLACK
           ============================
        */

        else
        {
            stop_car();
        }


        _delay_ms(10);
    }

    return 0;
}

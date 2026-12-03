#define F_CPU 1000000UL

#include <avr/io.h>
#include <util/delay.h>


/* =========================================================
   MOTOR SPEEDS

   PWM range: 0 - 255

   Left motor needs more power, so it gets 150.
   Right motor gets 120.
   ========================================================= */

#define LEFT_SPEED   150
#define RIGHT_SPEED  120


/* =========================================================
   LEFT MOTOR
   PB0 = IN1
   PB1 = IN2
   PD4 = ENA = physical pin 18
   ========================================================= */

void left_forward(void)
{
    PORTB |= (1 << PB0);
    PORTB &= ~(1 << PB1);
}

void left_stop(void)
{
    PORTB &= ~((1 << PB0) | (1 << PB1));
}


/* =========================================================
   RIGHT MOTOR
   PB2 = IN3
   PB3 = IN4
   PD5 = ENB = physical pin 19
   ========================================================= */

void right_forward(void)
{
    PORTB |= (1 << PB2);
    PORTB &= ~(1 << PB3);
}

void right_stop(void)
{
    PORTB &= ~((1 << PB2) | (1 << PB3));
}


/* =========================================================
   PWM INITIALIZATION

   PD4 = OC1B = ENA
   PD5 = OC1A = ENB

   Timer1 Fast PWM 8-bit
   Prescaler = 8
   ========================================================= */

void pwm_init(void)
{
    DDRD |= (1 << PD4) |
            (1 << PD5);

    TCCR1A = (1 << WGM10);

    TCCR1B = (1 << WGM12);

    TCCR1A |= (1 << COM1A1) |
              (1 << COM1B1);

    TCCR1B |= (1 << CS11);

    OCR1A = 0;
    OCR1B = 0;
}


/* =========================================================
   SET MOTOR PWM

   left_speed  → PD4 / ENA / OCR1B
   right_speed → PD5 / ENB / OCR1A
   ========================================================= */

void set_speed(unsigned char left_speed,
               unsigned char right_speed)
{
    OCR1B = left_speed;
    OCR1A = right_speed;
}


/* =========================================================
   FORWARD
   ========================================================= */

void forward(void)
{
    left_forward();
    right_forward();

    set_speed(LEFT_SPEED, RIGHT_SPEED);
}


/* =========================================================
   STOP
   ========================================================= */

void stop_car(void)
{
    set_speed(0, 0);

    left_stop();
    right_stop();
}


/* =========================================================
   HC-SR04

   PD2 = TRIG
   PD3 = ECHO
   ========================================================= */

unsigned int get_distance_cm(void)
{
    unsigned int count = 0;


    /* TRIG LOW */

    PORTD &= ~(1 << PD2);

    _delay_us(2);


    /* 10 us trigger pulse */

    PORTD |= (1 << PD2);

    _delay_us(10);

    PORTD &= ~(1 << PD2);


    /* Wait for ECHO HIGH */

    unsigned long timeout = 0;

    while (!(PIND & (1 << PD3)))
    {
        _delay_us(1);

        timeout++;

        if (timeout > 30000)
        {
            return 999;
        }
    }


    /* Measure ECHO HIGH */

    while (PIND & (1 << PD3))
    {
        _delay_us(1);

        count++;

        if (count >= 25000)
        {
            return 999;
        }
    }


    /* Convert to centimeters */

    return count / 58;
}


/* =========================================================
   MAIN
   ========================================================= */

int main(void)
{
    /*
       IR SENSORS

       PA0 PA1 PA2 PA3 PA4

       WHITE = 1
       BLACK = 0
    */

    DDRA &= ~((1 << PA0) |
              (1 << PA1) |
              (1 << PA2) |
              (1 << PA3) |
              (1 << PA4));


    /*
       L298N DIRECTION

       PB0 = IN1
       PB1 = IN2
       PB2 = IN3
       PB3 = IN4
    */

    DDRB |= (1 << PB0) |
            (1 << PB1) |
            (1 << PB2) |
            (1 << PB3);


    /*
       HC-SR04

       PD2 = TRIG
       PD3 = ECHO
    */

    DDRD |= (1 << PD2);

    DDRD &= ~(1 << PD3);

    PORTD &= ~(1 << PD2);


    /*
       PWM

       PD4 = ENA
       PD5 = ENB
    */

    pwm_init();


    /* Initially stopped */

    stop_car();


    while (1)
    {
        /* =================================================
           HC-SR04
           ================================================= */

        unsigned int distance = get_distance_cm();


        /*
           OBJECT WITHIN 25 CM
        */

        if (distance <= 25)
        {
            stop_car();


            /*
               Stay stopped until object is removed.
            */

            while (get_distance_cm() <= 25)
            {
                stop_car();

                _delay_ms(50);
            }
        }


        /* =================================================
           READ IR SENSORS
           ================================================= */

        unsigned char s0 =
            (PINA & (1 << PA0)) != 0;

        unsigned char s1 =
            (PINA & (1 << PA1)) != 0;

        unsigned char s2 =
            (PINA & (1 << PA2)) != 0;

        unsigned char s3 =
            (PINA & (1 << PA3)) != 0;

        unsigned char s4 =
            (PINA & (1 << PA4)) != 0;


        /* =================================================
           FORWARD

           11111
           01110
           00100
           ================================================= */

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


        /* =================================================
           LEFT TURN

           Left motor  = STOP
           Right motor = RIGHT_SPEED
           ================================================= */

        else if (s0 || s1)
        {
            left_stop();
            right_forward();

            set_speed(0, RIGHT_SPEED);
        }


        /* =================================================
           RIGHT TURN

           Left motor  = LEFT_SPEED
           Right motor = STOP
           ================================================= */

        else if (s3 || s4)
        {
            left_forward();
            right_stop();

            set_speed(LEFT_SPEED, 0);
        }


        /* =================================================
           ALL BLACK / NOTHING
           ================================================= */

        else
        {
            stop_car();
        }


        _delay_ms(10);
    }

    return 0;
}

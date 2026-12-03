/*
 * Simple LCD Test with HW-61 I2C Adapter
 * ATmega32 + HW-61 (PCF8574)
 *
 * Connections:
 *   HW-61 VCC  → 5V
 *   HW-61 GND  → GND
 *   HW-61 SDA  → PD0 (Pin 25)
 *   HW-61 SCL  → PD1 (Pin 26)
 *
 * F_CPU = 1 MHz
 */

#include <avr/io.h>
#include <util/delay.h>

/* ==================== I2C Definitions ==================== */
#define LCD_I2C_ADDR 0x27  // Common address (try 0x3F if this doesn't work)

/* ==================== I2C Functions ==================== */

void I2C_Init(void)
{
    // Set prescaler to 4, TWBR to 2 for ~100 kHz at 1 MHz
    TWSR = (1 << TWPS0);     // Prescaler = 4
    TWBR = 0x02;              // For 100 kHz
    
    // Enable TWI (I2C)
    TWCR = (1 << TWEN);
}

void I2C_Start(void)
{
    TWCR = (1 << TWINT) | (1 << TWSTA) | (1 << TWEN);
    while (!(TWCR & (1 << TWINT)));
}

void I2C_Stop(void)
{
    TWCR = (1 << TWINT) | (1 << TWSTO) | (1 << TWEN);
}

void I2C_Write(uint8_t data)
{
    TWDR = data;
    TWCR = (1 << TWINT) | (1 << TWEN);
    while (!(TWCR & (1 << TWINT)));
}

/* ==================== LCD Functions ==================== */

void LCD_Write(uint8_t data, uint8_t mode)
{
    uint8_t high_nibble = (data & 0xF0);
    uint8_t low_nibble = ((data << 4) & 0xF0);
    uint8_t control = 0x00;
    
    // If mode = 1, set RS bit for data
    if (mode)
        control = (1 << 1);  // RS = 1 for data
    
    // Send HIGH nibble
    I2C_Start();
    I2C_Write(LCD_I2C_ADDR << 1);  // Write address
    I2C_Write(high_nibble | control | (1 << 2) | 0x08);  // EN=1, Backlight ON
    _delay_us(1);
    I2C_Write(high_nibble | control | 0x08);  // EN=0
    I2C_Stop();
    
    // Send LOW nibble
    I2C_Start();
    I2C_Write(LCD_I2C_ADDR << 1);
    I2C_Write(low_nibble | control | (1 << 2) | 0x08);  // EN=1
    _delay_us(1);
    I2C_Write(low_nibble | control | 0x08);  // EN=0
    I2C_Stop();
    
    _delay_us(50);
}

void LCD_Init(void)
{
    _delay_ms(50);
    
    // Initialize in 4-bit mode
    LCD_Write(0x33, 0);
    _delay_ms(5);
    LCD_Write(0x32, 0);
    _delay_ms(5);
    
    // Function set: 4-bit, 2 lines, 5x8 dots
    LCD_Write(0x28, 0);
    _delay_ms(1);
    
    // Display ON, Cursor OFF, Blink OFF
    LCD_Write(0x0C, 0);
    _delay_ms(1);
    
    // Clear display
    LCD_Write(0x01, 0);
    _delay_ms(5);
    
    // Entry mode: Increment, No shift
    LCD_Write(0x06, 0);
    _delay_ms(1);
    
    // Return home
    LCD_Write(0x02, 0);
    _delay_ms(5);
}

void LCD_Clear(void)
{
    LCD_Write(0x01, 0);
    _delay_ms(5);
}

void LCD_SetCursor(uint8_t row, uint8_t col)
{
    uint8_t address;
    
    if (row == 1)
        address = 0x00 + col;   // Row 1: 0x00-0x0F
    else if (row == 2)
        address = 0x40 + col;   // Row 2: 0x40-0x4F
    else
        address = 0x00 + col;
    
    LCD_Write(0x80 | address, 0);
    _delay_us(50);
}

void LCD_WriteChar(char c)
{
    LCD_Write(c, 1);  // 1 = Data mode
}

void LCD_WriteString(const char* str)
{
    while (*str)
    {
        LCD_WriteChar(*str++);
    }
}

/* ==================== Main Function ==================== */

int main(void)
{
    // Set I2C pins (PD0, PD1) as outputs
    DDRD |= (1 << PD0) | (1 << PD1);
    
    // Enable pull-up resistors on I2C lines
    PORTD |= (1 << PD0) | (1 << PD1);
    
    // Initialize I2C
    I2C_Init();
    _delay_ms(100);
    
    // Initialize LCD
    LCD_Init();
    _delay_ms(100);
    
    // Clear the screen
    LCD_Clear();
    _delay_ms(10);
    
    // ==========================================
    // WRITE SOMETHING ON THE LCD!
    // ==========================================
    
    // Line 1: Hello World
    LCD_SetCursor(1, 0);
    LCD_WriteString("Hello, World!");
    
    // Line 2: CSE 316
    LCD_SetCursor(2, 0);
    LCD_WriteString("CSE 316 - I2C LCD");
    
    // Optional: Wait and show another message
    _delay_ms(3000);
    
    LCD_Clear();
    LCD_SetCursor(1, 0);
    LCD_WriteString("HW-61 Working!");
    LCD_SetCursor(2, 0);
    LCD_WriteString("SDA=PD0 SCL=PD1");
    
    while (1)
    {
        // Program stays here forever
        // You can add more code here later
    }
    
    return 0;
}

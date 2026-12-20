#include "i2c.h"

static uint8_t i2c_timeout_flag = 0;

static uint8_t i2c_wait(void){
    uint16_t counter = I2C_TIMEOUT;
    while(counter > 0 && !(TWCR & (1 << TWINT))){ counter--; };
    if((TWCR & (1 << TWINT))){ return 0; }
    TWCR = 0;
    TWCR = (1 << TWEN);
    i2c_timeout_flag = 1;
    return 1;
}

void i2c_init(void)
{
    TWSR &= ~((1 << TWPS1) |(1 << TWPS0));  // Prescaler = 1 -> clear bit0 and bit1
    TWBR = F_CPU / (2*I2C_FREQ) - 8;        // select SCL 
    TWCR = (1 << TWEN);                     // enable TWI
}

uint8_t i2c_start(void)
{
    TWCR = (1 << TWINT) | (1 << TWSTA) | (1 << TWEN);   // enable TWCR
    if(i2c_wait()) return 0xFF;
    uint8_t status_code = TWSR & 0xF8;                  // status code
    return status_code;
}

uint8_t i2c_write(uint8_t data)
{
    TWDR = data;
    TWCR = (1 << TWINT) | (1 << TWEN);
    if(i2c_wait()) return 0xFF;
    uint8_t status_code = TWSR & 0xF8;
    return status_code;
}

void i2c_stop(void)
{
    TWCR = (1 << TWINT) | (1 << TWSTO) | (1 << TWEN);
    uint16_t counter = I2C_TIMEOUT;
    while(counter > 0 && (TWCR & (1 << TWSTO))){ counter--; };
}

uint8_t i2c_read_ack(void)
{
    TWCR = (1 << TWEA) | (1 << TWINT) | (1 << TWEN);
    i2c_wait();
    uint8_t data = TWDR;
    return data;
}

uint8_t i2c_read_nack(void)
{
    TWCR = (1 << TWINT) | (0 << TWEA) | (1 << TWEN);    // TWEA = 0 -> NACK
    i2c_wait();
    uint8_t data = TWDR;
    return data;
}

uint8_t i2c_write_reg(uint8_t addr, uint8_t reg, uint8_t value)
{   
    uint8_t status_code;
    status_code = i2c_start();
    if(status_code != 0x08){ i2c_stop(); return status_code; }

    uint8_t data = (addr << 1) | 0;
    status_code = i2c_write(data);
    if(status_code != 0x18){ i2c_stop(); return status_code; }

    status_code = i2c_write(reg);
    if(status_code != 0x28){ i2c_stop(); return status_code; }

    status_code = i2c_write(value);
    if(status_code != 0x28){ i2c_stop(); return status_code; }

    i2c_stop();
    return 0;
}

uint8_t i2c_read_reg(uint8_t addr, uint8_t reg, uint8_t *value)
{
    uint8_t status_code, data;

    // Take the bus (expected status: 0x08)
    status_code = i2c_start();
    if(status_code != 0x08){ i2c_stop(); return status_code; }

    // address MPU, write (expected status: 0x18)
    data = (addr << 1) | 0;
    status_code = i2c_write(data);
    if(status_code != 0x18){ i2c_stop(); return status_code; }

    // set register poiner (expected status: 0x28)
    status_code = i2c_write(reg);
    if(status_code != 0x28){ i2c_stop(); return status_code; }

    // repeated start (expected status: 0x10)
    status_code = i2c_start();
    if(status_code != 0x10){ i2c_stop(); return status_code; }

    // address MPU, read (expected status: 0x40)
    data = (addr << 1) | 1;
    status_code = i2c_write(data);
    if(status_code != 0x40){ i2c_stop(); return status_code; }

    // read the byte, last one -> NACK (returns value)
    *value = i2c_read_nack();

    i2c_stop();
    return 0;
}

uint8_t i2c_read_regs(uint8_t addr, uint8_t reg, uint8_t *buf, uint8_t len)
{
    uint8_t status_code, data;
    i2c_timeout_flag = 0;
    
    // Take the bus (expected status: 0x08)
    status_code = i2c_start();
    if(status_code != 0x08){ i2c_stop(); return status_code; }

    // address MPU, write (expected status: 0x18)
    data = (addr << 1) | 0;
    status_code = i2c_write(data);
    if(status_code != 0x18){ i2c_stop(); return status_code; }

    // set register poiner (expected status: 0x28)
    status_code = i2c_write(reg);
    if(status_code != 0x28){ i2c_stop(); return status_code; }

    // repeated start (expected status: 0x10)
    status_code = i2c_start();
    if(status_code != 0x10){ i2c_stop(); return status_code; }

    // address MPU, read (expected status: 0x40)
    data = (addr << 1) | 1;
    status_code = i2c_write(data);
    if(status_code != 0x40){ i2c_stop(); return status_code; }

    // iterate over registers
    int i = 0;
    for(i=0; i<len-1; i++){
        // read each byte, except the last -> ACK (returns value)
        buf[i] = i2c_read_ack();
    }

    // read the last byte -> NACK (returns value)
    buf[i] = i2c_read_nack();

    i2c_stop();
    if(i2c_timeout_flag){ return 0xFF; }
    return 0;
}
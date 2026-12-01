#include "i2c1.h"

#define I2C1_SPEED_HZ 100000u
#define I2C1_TIMEOUT  100000u

#define I2C1_ERRORS (I2C_SR1_BERR | I2C_SR1_ARLO | I2C_SR1_AF | \
                     I2C_SR1_OVR | I2C_SR1_TIMEOUT)

static bool I2C1_WaitFlag(uint32_t flag)
{
    uint32_t timeout = I2C1_TIMEOUT;

    while (timeout-- > 0u)
    {
        uint32_t status = I2C1->SR1;
        if ((status & I2C1_ERRORS) != 0u)
            return false;
        if ((status & flag) != 0u)
            return true;
    }
    return false;
}

static bool I2C1_WaitIdle(void)
{
    uint32_t timeout = I2C1_TIMEOUT;

    while (timeout-- > 0u)
    {
        if (((I2C1->SR2 & I2C_SR2_BUSY) == 0u) &&
            ((I2C1->CR1 & I2C_CR1_STOP) == 0u))
            return true;
    }
    return false;
}

static void I2C1_ClearADDR(void)
{
    (void)I2C1->SR1;
    (void)I2C1->SR2;
}

static void I2C1_Abort(void)
{
    // Only the current bus master should generate STOP.
    if ((I2C1->SR2 & I2C_SR2_MSL) != 0u)
        I2C1->CR1 |= I2C_CR1_STOP;

    I2C1->SR1 &= ~I2C1_ERRORS;
    I2C1->CR1 &= ~I2C_CR1_POS;
    I2C1->CR1 |= I2C_CR1_ACK;
}

static bool I2C1_Start(uint8_t address, bool read)
{
    I2C1->CR1 |= I2C_CR1_START;
    if (!I2C1_WaitFlag(I2C_SR1_SB))
        return false;

    I2C1->DR = ((uint32_t)address * 2u) | (read ? 0x01 : 0x00);
    return I2C1_WaitFlag(I2C_SR1_ADDR);
}

// Called after the read address was ACKed; ADDR is still set.
static bool I2C1_Receive(uint8_t *data, uint16_t length)
{
    uint16_t index = 0u;
    uint32_t irq;

    if (length == 1u)
    {
        irq = __get_PRIMASK();
        __disable_irq();
        I2C1->CR1 &= ~I2C_CR1_ACK;
        I2C1_ClearADDR();
        I2C1->CR1 |= I2C_CR1_STOP;
        __set_PRIMASK(irq);

        if (!I2C1_WaitFlag(I2C_SR1_RXNE))
            return false;
        data[0] = (uint8_t)I2C1->DR;
    }
    else if (length == 2u)
    {
        irq = __get_PRIMASK();
        __disable_irq();
        I2C1->CR1 |= I2C_CR1_POS;
        I2C1->CR1 &= ~I2C_CR1_ACK;
        I2C1_ClearADDR();
        __set_PRIMASK(irq);

        if (!I2C1_WaitFlag(I2C_SR1_BTF))
            return false;

        irq = __get_PRIMASK();
        __disable_irq();
        I2C1->CR1 |= I2C_CR1_STOP;
        data[0] = (uint8_t)I2C1->DR;
        data[1] = (uint8_t)I2C1->DR;
        __set_PRIMASK(irq);
    }
    else
    {
        I2C1_ClearADDR();

        while ((uint16_t)(length - index) > 3u)
        {
            if (!I2C1_WaitFlag(I2C_SR1_RXNE))
                return false;
            data[index++] = (uint8_t)I2C1->DR;
        }

        if (!I2C1_WaitFlag(I2C_SR1_BTF))
            return false;

        irq = __get_PRIMASK();
        __disable_irq();
        I2C1->CR1 &= ~I2C_CR1_ACK;
        data[index++] = (uint8_t)I2C1->DR;
        __set_PRIMASK(irq);

        if (!I2C1_WaitFlag(I2C_SR1_BTF))
            return false;

        irq = __get_PRIMASK();
        __disable_irq();
        I2C1->CR1 |= I2C_CR1_STOP;
        data[index++] = (uint8_t)I2C1->DR;
        data[index] = (uint8_t)I2C1->DR;
        __set_PRIMASK(irq);
    }

    if (!I2C1_WaitIdle())
        return false;

    I2C1->CR1 &= ~I2C_CR1_POS;
    I2C1->CR1 |= I2C_CR1_ACK;
    return true;
}

void I2C1_Init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN;
    RCC->APB1ENR |= RCC_APB1ENR_I2C1EN;
    (void)RCC->APB1ENR;

    // PB8/PB9: alternate function 4, open-drain, external pull-ups.
    GPIOB->MODER &= ~0x000F0000;
    GPIOB->MODER |=  0x000A0000;
    GPIOB->OTYPER |= 0x00000300;
    GPIOB->OSPEEDR &= ~0x000F0000;
    GPIOB->OSPEEDR |=  0x000A0000;
    GPIOB->PUPDR &= ~0x000F0000;
    GPIOB->AFR[1] &= ~0x000000FF;
    GPIOB->AFR[1] |=  0x00000044;

    // Reset I2C1; only call Init when no transfers are active.
    RCC->APB1RSTR |= RCC_APB1RSTR_I2C1RST;
    RCC->APB1RSTR &= ~RCC_APB1RSTR_I2C1RST;

    // Derive APB1 clock from the current RCC clock tree.
    SystemCoreClockUpdate();
    static const uint8_t apb_divisors[8] = {1, 1, 1, 1, 2, 4, 8, 16};
    uint32_t ppre1 = (RCC->CFGR & 0x00001C00) / 0x00000400;
    uint32_t divisor = apb_divisors[ppre1];
    uint32_t pclk1 = SystemCoreClock / divisor;
    uint32_t pclk1_mhz = pclk1 / 1000000u;

    // Standard mode (100 kHz): CCR = PCLK1 / (2 * 100 kHz).
    uint32_t ccr = (pclk1 + 2u * I2C1_SPEED_HZ - 1u) /
                   (2u * I2C1_SPEED_HZ);
    if (ccr < 4u)
        ccr = 4u;

    I2C1->CR1 = 0;                // Disable peripheral during timing setup
    I2C1->CR2 = pclk1_mhz;       // Peripheral clock in MHz
    I2C1->OAR1 = 0x4000;         // Required reserved bit
    I2C1->CCR = ccr;             // Standard mode, duty cycle 1:1
    I2C1->TRISE = pclk1_mhz + 1u; // 1000 ns maximum rise time
    I2C1->CR1 = I2C_CR1_ACK | I2C_CR1_PE;
}

bool I2C1_Write(uint8_t address, const uint8_t *data, uint16_t length)
{
    if (address > 0x7F || data == 0 || length == 0u || !I2C1_WaitIdle())
        return false;

    if (!I2C1_Start(address, false))
        goto error;
    I2C1_ClearADDR();

    for (uint16_t i = 0u; i < length; ++i)
    {
        if (!I2C1_WaitFlag(I2C_SR1_TXE))
            goto error;
        I2C1->DR = data[i];
    }

    if (!I2C1_WaitFlag(I2C_SR1_BTF))
        goto error;

    I2C1->CR1 |= I2C_CR1_STOP;
    return I2C1_WaitIdle();

error:
    I2C1_Abort();
    return false;
}

bool I2C1_Read(uint8_t address, uint8_t *data, uint16_t length)
{
    if (address > 0x7F || data == 0 || length == 0u || !I2C1_WaitIdle())
        return false;

    I2C1->CR1 &= ~I2C_CR1_POS;
    I2C1->CR1 |= I2C_CR1_ACK;

    if (!I2C1_Start(address, true))
        goto error;
    if (!I2C1_Receive(data, length))
        goto error;
    return true;

error:
    I2C1_Abort();
    return false;
}

bool I2C1_ReadRegister(uint8_t address, uint8_t reg,
                       uint8_t *data, uint16_t length)
{
    if (address > 0x7F || data == 0 || length == 0u || !I2C1_WaitIdle())
        return false;

    if (!I2C1_Start(address, false))
        goto error;
    I2C1_ClearADDR();

    if (!I2C1_WaitFlag(I2C_SR1_TXE))
        goto error;
    I2C1->DR = reg;
    if (!I2C1_WaitFlag(I2C_SR1_BTF))
        goto error;

    // Repeated START; keep control of the bus between pointer write and read.
    I2C1->CR1 &= ~I2C_CR1_POS;
    I2C1->CR1 |= I2C_CR1_ACK;
    if (!I2C1_Start(address, true))
        goto error;
    if (!I2C1_Receive(data, length))
        goto error;
    return true;

error:
    I2C1_Abort();
    return false;
}

bool I2C1_WriteRegister(uint8_t address, uint8_t reg, uint8_t value)
{
    uint8_t packet[2] = {reg, value};
    return I2C1_Write(address, packet, 2u);
}

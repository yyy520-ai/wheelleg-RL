/* MC02 pinout/register setup referenced from dm-mc02-master/CtrBoard-H7_IMU.
 * Bounded polling transfers deliberately avoid that example's DMA1 streams,
 * which are already assigned to UARTs in this template. */
#include "mc02_bmi088.h"
#include "main.h"
#include "cmsis_os.h"
#include <string.h>

static SPI_HandleTypeDef imu_spi;
static uint32_t previous_sensor_time;
static uint8_t have_sensor_time;

static void delay_ms(uint32_t ms)
{
    uint32_t ticks=(ms*osKernelGetTickFreq()+999U)/1000U;
    osDelay(ticks ? ticks : 1U);
}
static int bus_init(void)
{
    GPIO_InitTypeDef gpio={0};
    RCC_PeriphCLKInitTypeDef clock={0};
    if (imu_spi.Instance==SPI2) HAL_SPI_DeInit(&imu_spi);
    clock.PeriphClockSelection=RCC_PERIPHCLK_SPI2;
    clock.Spi123ClockSelection=RCC_SPI123CLKSOURCE_PLL;
    if (HAL_RCCEx_PeriphCLKConfig(&clock)!=HAL_OK) return 0;
    __HAL_RCC_SPI2_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE(); __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_SYSCFG_CLK_ENABLE();
    HAL_SYSCFG_AnalogSwitchConfig(SYSCFG_SWITCH_PC2,SYSCFG_SWITCH_PC2_CLOSE);
    HAL_SYSCFG_AnalogSwitchConfig(SYSCFG_SWITCH_PC3,SYSCFG_SWITCH_PC3_CLOSE);
    HAL_GPIO_WritePin(GPIOC,GPIO_PIN_0|GPIO_PIN_3,GPIO_PIN_SET);
    gpio.Pin=GPIO_PIN_0|GPIO_PIN_3; gpio.Mode=GPIO_MODE_OUTPUT_PP;
    gpio.Pull=GPIO_NOPULL; gpio.Speed=GPIO_SPEED_FREQ_VERY_HIGH;
    HAL_GPIO_Init(GPIOC,&gpio);
    gpio.Pin=GPIO_PIN_1|GPIO_PIN_2; gpio.Mode=GPIO_MODE_AF_PP; gpio.Alternate=GPIO_AF5_SPI2;
    HAL_GPIO_Init(GPIOC,&gpio);
    gpio.Pin=GPIO_PIN_13; HAL_GPIO_Init(GPIOB,&gpio);
    memset(&imu_spi,0,sizeof(imu_spi));
    imu_spi.Instance=SPI2;
    imu_spi.Init.Mode=SPI_MODE_MASTER; imu_spi.Init.Direction=SPI_DIRECTION_2LINES;
    imu_spi.Init.DataSize=SPI_DATASIZE_8BIT;
    imu_spi.Init.CLKPolarity=SPI_POLARITY_HIGH; imu_spi.Init.CLKPhase=SPI_PHASE_2EDGE;
    imu_spi.Init.NSS=SPI_NSS_SOFT;
    /* PLL1Q 275 MHz / 32 = 8.594 MHz on current target, below BMI088 10 MHz. */
    imu_spi.Init.BaudRatePrescaler=SPI_BAUDRATEPRESCALER_32;
    imu_spi.Init.FirstBit=SPI_FIRSTBIT_MSB; imu_spi.Init.TIMode=SPI_TIMODE_DISABLE;
    imu_spi.Init.CRCCalculation=SPI_CRCCALCULATION_DISABLE;
    imu_spi.Init.NSSPMode=SPI_NSS_PULSE_DISABLE;
    imu_spi.Init.NSSPolarity=SPI_NSS_POLARITY_LOW;
    imu_spi.Init.FifoThreshold=SPI_FIFO_THRESHOLD_01DATA;
    imu_spi.Init.MasterKeepIOState=SPI_MASTER_KEEP_IO_STATE_ENABLE;
    return HAL_SPI_Init(&imu_spi)==HAL_OK;
}
static int transfer(int accel, uint8_t *tx, uint8_t *rx, uint16_t len)
{
    HAL_StatusTypeDef status;
    uint16_t pin=accel ? GPIO_PIN_0 : GPIO_PIN_3;
    HAL_GPIO_WritePin(GPIOC,pin,GPIO_PIN_RESET);
    status=HAL_SPI_TransmitReceive(&imu_spi,tx,rx,len,2U);
    HAL_GPIO_WritePin(GPIOC,pin,GPIO_PIN_SET);
    return status==HAL_OK;
}
static int read_regs(int accel,uint8_t reg,uint8_t *data,uint16_t len)
{
    uint8_t tx[16]={0},rx[16]={0};
    uint16_t skip=accel ? 2U : 1U;
    if (len+skip>sizeof(tx)) return 0;
    tx[0]=reg|0x80U;
    if (!transfer(accel,tx,rx,len+skip)) return 0;
    memcpy(data,rx+skip,len); return 1;
}
static int write_reg(int accel,uint8_t reg,uint8_t value)
{
    uint8_t tx[2],rx[2]; tx[0]=reg; tx[1]=value;
    return transfer(accel,tx,rx,2);
}
static int config_reg(int accel,uint8_t reg,uint8_t value)
{
    uint8_t check;
    if (!write_reg(accel,reg,value)) return 0;
    delay_ms(2);
    return read_regs(accel,reg,&check,1) && check==value;
}
int MC02_BMI088_Init(void)
{
    uint8_t id;
    have_sensor_time=0;
    if (!bus_init()) return 1;
    delay_ms(100);
    /* First accelerometer transaction switches its interface to SPI. */
    if (!read_regs(1,0,&id,1)) return 2;
    delay_ms(2);
    if (!write_reg(1,0x7e,0xb6) || !write_reg(0,0x14,0xb6)) return 2;
    delay_ms(100);
    if (!read_regs(1,0,&id,1)) return 2;
    delay_ms(2);
    if (!read_regs(1,0,&id,1) || id!=0x1e) return 3;
    if (!read_regs(0,0,&id,1) || id!=0x0f) return 4;
    /* Accel +-3g, normal filtering 800 Hz; gyro +-2000 deg/s, 1 kHz/116 Hz. */
    if (!config_reg(1,0x7d,0x04) || !config_reg(1,0x7c,0x00) ||
        !config_reg(1,0x40,0xab) || !config_reg(1,0x41,0x00) ||
        !config_reg(0,0x0f,0x00) || !config_reg(0,0x10,0x82) ||
        !config_reg(0,0x11,0x00) || !config_reg(0,0x15,0x80)) return 5;
    delay_ms(50); return 0;
}
static int16_t signed16(const uint8_t *p) { return (int16_t)((uint16_t)p[0]|((uint16_t)p[1]<<8)); }
int MC02_BMI088_Read(MC02_BMI088Sample *s)
{
    uint8_t a[9],g[8],t[2],status,id; int i,temp; int16_t ar,gr;
    uint32_t sensor_time;
    if (!s) return -1;
    if (!read_regs(1,0,&id,1) || id!=0x1e || !read_regs(0,0,&id,1) || id!=0x0f) return -1;
    if (!read_regs(1,0x03,&status,1)) return -1;
    if (!(status&0x80)) return 0;
    /* GYRO_INT_STAT_1.drdy is a 280-400 us pulse (datasheet 5.5.3),
     * not a latched unread-data flag. A 2 ms poll may miss every pulse.
     * Read the latest gyro sample directly: configured ODR is 1 kHz,
     * faster than this task. ACC_STATUS remains the latched freshness gate. */
    if (!read_regs(1,0x12,a,9) || !read_regs(0,0x02,g,6) || !read_regs(1,0x22,t,2)) return -1;
    sensor_time=(uint32_t)a[6]|((uint32_t)a[7]<<8)|((uint32_t)a[8]<<16);
    if (have_sensor_time && sensor_time==previous_sensor_time) return 0;
    previous_sensor_time=sensor_time; have_sensor_time=1;
    for(i=0;i<3;++i) {
        ar=signed16(a+2*i); gr=signed16(g+2*i);
        if (ar>32700 || ar<-32700 || gr>32700 || gr<-32700) return -1;
        s->accel[i]=(float)ar*(3.0f*9.80665f/32768.0f);
        s->gyro[i]=(float)gr*(2000.0f*0.0174532925199433f/32768.0f);
    }
    temp=((int)t[0]<<3)|(t[1]>>5); if(temp>1023) temp-=2048;
    s->temperature=23.0f+.125f*(float)temp; s->sensor_time=sensor_time;
    return 1;
}

#include "app_ICM42688_drv.h"
#include "tasks.h"
#if defined(ICM_USE_HARD_SPI)
#elif defined(ICM_USE_HARD_I2C)
#include "bsp_cpu_i2c2.h"
#endif
#include "stdio.h"

//static float accSensitivity;   //加速度的最小分辨率 mg/LSB
//static float gyroSensitivity;    //陀螺仪的最小分辨率

///*ICM42688使用的ms级延时函数，须由用户提供。*/
//#define ICM42688DelayMs(_nms)  HAL_Delay(_nms)

//#if defined(ICM_USE_HARD_SPI)

//#if SPI_HARDWARE_NSS == 0
//#define ICM_PORT_SPIX_CS		 GPIOB
//#define ICM_PIN_SPIX_CS	     GPIO_PIN_12
//#define ICM_SPI_CS_LOW()     HAL_GPIO_WritePin(ICM_PORT_SPIX_CS, ICM_PIN_SPIX_CS, GPIO_PIN_RESET)
//#define ICM_SPI_CS_HIGH()    HAL_GPIO_WritePin(ICM_PORT_SPIX_CS, ICM_PIN_SPIX_CS, GPIO_PIN_SET)
//#define ICM_RCC_SPIX_CS()    __HAL_RCC_GPIOB_CLK_ENABLE()
//#elif SPI_HARDWARE_NSS == 1
//#define ICM_SPI_CS_LOW()     
//#define ICM_SPI_CS_HIGH()
//#endif

////回调
//icm42688RawData_t acc_Data;
//icm42688RawData_t Gyro_Data;

//SPI_HandleTypeDef *ICM42688_SPI;
IMU_Data_t ICM42688;
//static uint8_t write_reg_num = 0;
//float gyroDiff[3], gNormDiff;


//uint8_t caliOffset = 0;

//void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
//{
//  switch(GPIO_Pin)
//  {
//    case GPIO_PIN_4:
//    {
////			ICM42688_Read(&ICM42688);
//			bsp_IcmGetRawData(&ICM42688);
////			bsp_IcmGetRawData(&(Message.accData),&(Message.GyroData));
////			Message.Angle_Calc(floatGyro[0], floatGyro[1], floatGyro[2], floatacc[0], floatacc[1], floatacc[2]);
////			Message.Angle_Calc((float)(Gyro_Data.x), (float)(Gyro_Data.y), (float)(Gyro_Data.z), (float)(acc_Data.x), (float)(acc_Data.y), (float)(acc_Data.z));
//      break;
//    }
//    default: break;
//  }
//}

///*******************************************************************************
//* 名    称： bsp_IcmSpixCsInit
//* 功    能： Icm SPI的CS控制引脚初始化
//* 入口参数： 无
//* 出口参数： 无
//* 作　　者： Baxiange
//* 创建日期： 2022-07-25
//* 修    改：
//* 修改日期：
//* 备    注：
//*******************************************************************************/
////void bsp_IcmSpixCsInit(void)
////{
////    GPIO_InitTypeDef GPIO_InitStruct = {0};

////    /* GPIO Ports Clock Enable */
////    ICM_RCC_SPIX_CS();

////    /*Configure GPIO pins */
////    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
////    GPIO_InitStruct.Pull = GPIO_NOPULL;
////    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
////    GPIO_InitStruct.Pin = ICM_PIN_SPIX_CS;
////    HAL_GPIO_Init(ICM_PORT_SPIX_CS, &GPIO_InitStruct);
////    HAL_GPIO_WritePin(ICM_PORT_SPIX_CS, ICM_PIN_SPIX_CS, GPIO_PIN_SET);
////}

///*******************************************************************************
//* 名    称： Icm_Spi_ReadWriteNbytes
//* 功    能： 使用SPI读写n个字节
//* 入口参数： pBuffer: 写入的数组  len:写入数组的长度
//* 出口参数： 无
//* 作　　者： Baxiange
//* 创建日期： 2022-07-25
//* 修    改：
//* 修改日期：
//* 备    注：
//*******************************************************************************/
//static void Icm_Spi_ReadWriteNbytes(uint8_t* pBuffer, uint8_t len)
//{
//  HAL_SPI_TransmitReceive(&ICM42688_infor,pBuffer,pBuffer,len,1000);
//}
//#elif defined(ICM_USE_HARD_I2C)
////iic接口
//#endif

///*******************************************************************************
//* 名    称： icm42688_read_reg
//* 功    能： 读取单个寄存器的值
//* 入口参数： reg: 寄存器地址
//* 出口参数： 当前寄存器地址的值
//* 作　　者： Baxiange
//* 创建日期： 2022-07-25
//* 修    改：
//* 修改日期：
//* 备    注： 使用SPI读取寄存器时要注意:最高位为读写位，详见datasheet page51.
//*******************************************************************************/
//static uint8_t icm42688_read_reg(uint8_t reg)
//{
//    uint8_t regval[2];

//#if defined(ICM_USE_HARD_SPI)
//    ICM_SPI_CS_LOW();
////		printf("ICM_SPI_CS_LOW\n");
//    regval[0]= reg |0x80;
//    /* 写入要读的寄存器地址 */
//    Icm_Spi_ReadWriteNbytes(regval, 2);
////    /* 读取寄存器数据 */
////    Icm_Spi_ReadWriteNbytes(&regval, 1);
//    ICM_SPI_CS_HIGH();
////		printf("ICM_SPI_CS_HIGH\n");
//#elif defined(ICM_USE_HARD_I2C)

//#endif

//    return regval[1];
//}

///*******************************************************************************
//* 名    称： icm42688_read_regs
//* 功    能： 连续读取多个寄存器的值
//* 入口参数： reg: 起始寄存器地址 *buf数据指针,uint16_t len长度
//* 出口参数： 无
//* 作　　者： Baxiange
//* 创建日期： 2022-07-25
//* 修    改：
//* 修改日期：
//* 备    注： 使用SPI读取寄存器时要注意:最高位为读写位，详见datasheet page50.
//*******************************************************************************/
//static void icm42688_read_regs(uint8_t reg, uint8_t* buf, uint16_t len)
//{
//  uint8_t Buffer[len+1];
//#if defined(ICM_USE_HARD_SPI)
//  Buffer[0]=reg|0x80;
//    ICM_SPI_CS_LOW();
//    /* 写入要读的寄存器地址 */
//    Icm_Spi_ReadWriteNbytes(Buffer, 1+len);
//    /* 读取寄存器数据 */
//  for(uint16_t i=0;i<len;i++)
//  {
//    *(buf+i)=Buffer[i+1];
//  }
//    ICM_SPI_CS_HIGH();
//#elif defined(ICM_USE_HARD_I2C)
//  
//#endif
//}


///*******************************************************************************
//* 名    称： icm42688_write_reg
//* 功    能： 向单个寄存器写数据
//* 入口参数： reg: 寄存器地址 value:数据
//* 出口参数： 0
//* 作　　者： Baxiange
//* 创建日期： 2022-07-25
//* 修    改：
//* 修改日期：
//* 备    注： 使用SPI读取寄存器时要注意:最高位为读写位，详见datasheet page50.
//*******************************************************************************/
//static uint8_t icm42688_write_reg(uint8_t reg, uint8_t value)
//{
//#if defined(ICM_USE_HARD_SPI)
//  uint8_t regval[2];
//  /* 写入要读的寄存器地址 */
//  regval[0]=reg;
///* 读取寄存器数据 */
//  regval[1]=value
//  ICM_SPI_CS_LOW();
//  Icm_Spi_ReadWriteNbytes(regval,2);
//  ICM_SPI_CS_HIGH();
//#elif defined(ICM_USE_HARD_I2C)
//  
//#endif
//    return 0;
//}



//float bsp_Icm42688GetAres(uint8_t Ascale)
//{
//    switch(Ascale)
//    {
//    // Possible accelerometer scales (and their register bit settings) are:
//    // 2 Gs (11), 4 Gs (10), 8 Gs (01), and 16 Gs  (00).
//		case AFS_2G:
//        accSensitivity = 10 / 16384.0f;
//        break;
//    case AFS_4G:
//        accSensitivity = 10 / 8192.0f;
//        break;
//    case AFS_8G:
//        accSensitivity = 10 / 4096.0f;
//        break;
//    case AFS_16G:
//        accSensitivity = 10 / 2048.0f;
//        break;
////    case AFS_2G:
////        accSensitivity = 20 / 32768.0f;
////        break;
////    case AFS_4G:
////        accSensitivity = 40 / 32768.0f;
////        break;
////    case AFS_8G:
////        accSensitivity = 80 / 32768.0f;
////        break;
////    case AFS_16G:
////        accSensitivity = 160 / 32768.0f;
////        break;
//    }

//    return accSensitivity;
//}

//float bsp_Icm42688GetGres(uint8_t Gscale)
//{
//    switch(Gscale)
//		{
//    case GFS_15_125DPS:
//        gyroSensitivity = PI/180/2097.2;
//        break;
//    case GFS_31_25DPS:
//        gyroSensitivity = PI/180/1048.6;
//        break;
//    case GFS_62_5DPS:
//				gyroSensitivity = PI/180/524.3;
//        break;
//    case GFS_125DPS:
//        gyroSensitivity = PI/180/262;
//        break;
//    case GFS_250DPS:
//		    gyroSensitivity = PI/180/131;
//        break;
//    case GFS_500DPS:
//        gyroSensitivity = PI/180/65.5;
//        break;
//    case GFS_1000DPS:
//        gyroSensitivity = PI/180/32.8;
//        break;
//    case GFS_2000DPS:
//			  gyroSensitivity = PI/180/16.4;
//        break;
//    }
////    {
////    case GFS_15_125DPS:
////        gyroSensitivity = 15.625f / 32768.0;
////        break;
////    case GFS_31_25DPS:
////        gyroSensitivity = 31.25f / 32768.0;
////        break;
////    case GFS_62_5DPS:
////        gyroSensitivity = 62.5f / 32768.0;
////        break;
////    case GFS_125DPS:
////        gyroSensitivity = 125.0f / 32768.0;
////        break;
////    case GFS_250DPS:
////        gyroSensitivity = 250.0f / 32768.0;
////        break;
////    case GFS_500DPS:
////        gyroSensitivity = 500.0f / 32768.0;
////        break;
////    case GFS_1000DPS:
////        gyroSensitivity = 1000.0f / 32768.0;
////        break;
////    case GFS_2000DPS:
////        gyroSensitivity = 2000.0f / 32768.0f;
////        break;
////    }
//    return gyroSensitivity;
//}

///*******************************************************************************
//* 名    称： bsp_Icm42688RegCfg
//* 功    能： Icm42688 寄存器配置
//* 入口参数： 无
//* 出口参数： 无
//* 作　　者： Baxiange
//* 创建日期： 2022-07-25
//* 修    改：
//* 修改日期：
//* 备    注：
//*******************************************************************************/
//int8_t bsp_Icm42688RegCfg(void)
//{
//    uint8_t reg_val = 0;
//    /* 读取 who am i 寄存器 */
//    reg_val = icm42688_read_reg(ICM42688_WHO_AM_I);
////		printf("reg_val:%d\n",reg_val);
//    icm42688_write_reg(ICM42688_REG_BANK_SEL, 0); //设置bank 0区域寄存器
//    icm42688_write_reg(ICM42688_REG_BANK_SEL, 0x01); //软复位传感器
//    ICM42688DelayMs(100);


//    if(reg_val == ICM42688_ID)
//    {
//        icm42688_write_reg(ICM42688_REG_BANK_SEL, 1); //设置bank 1区域寄存器
//        icm42688_write_reg(ICM42688_INTF_CONFIG4, 0x02); //设置为4线SPI通信

//        icm42688_write_reg(ICM42688_REG_BANK_SEL, 0); //设置bank 0区域寄存器
//        icm42688_write_reg(ICM42688_FIFO_CONFIG, 0x40); //Stream-to-FIFO Mode(page63)


//        reg_val = icm42688_read_reg(ICM42688_INT_SOURCE0);
//        icm42688_write_reg(ICM42688_INT_SOURCE0, 0x00);
//        icm42688_write_reg(ICM42688_FIFO_CONFIG2, 0x00); // watermark
//        icm42688_write_reg(ICM42688_FIFO_CONFIG3, 0x02); // watermark
//        icm42688_write_reg(ICM42688_INT_SOURCE0, reg_val);
//        icm42688_write_reg(ICM42688_FIFO_CONFIG1, 0x63); // Enable the accel and gyro to the FIFO

//        icm42688_write_reg(ICM42688_REG_BANK_SEL, 0x00);
//        reg_val = icm42688_read_reg(ICM42688_INT_CONFIG);
//        reg_val |= (1 << 1);
//        reg_val |= 1 ;
//        icm42688_write_reg(ICM42688_INT_CONFIG, reg_val);//设置中断1为脉冲模式，推挽输出，低电平有效
//      
//        icm42688_write_reg(ICM42688_REG_BANK_SEL, 0x00);
//        reg_val = icm42688_read_reg(ICM42688_INT_SOURCE0);
//        reg_val |= (1 << 3); //
//        icm42688_write_reg(ICM42688_INT_SOURCE0, reg_val);
//      
//        icm42688_write_reg(ICM42688_REG_BANK_SEL, 0x00);
//        reg_val = icm42688_read_reg(ICM42688_INT_CONFIG1);
//        reg_val &= 0XEF;
//        icm42688_write_reg(ICM42688_INT_CONFIG1, reg_val);//

//        bsp_Icm42688GetAres(AFS_8G);
//        icm42688_write_reg(ICM42688_REG_BANK_SEL, 0x00);
//        reg_val = icm42688_read_reg(ICM42688_ACCEL_CONFIG0);//page74
//        reg_val |= (AFS_8G << 5);   //量程 ±8g
//        reg_val |= (AODR_50Hz);     //输出速率 50HZ
//        icm42688_write_reg(ICM42688_ACCEL_CONFIG0, reg_val);

//        bsp_Icm42688GetGres(GFS_1000DPS);
//        icm42688_write_reg(ICM42688_REG_BANK_SEL, 0x00);
//        reg_val = icm42688_read_reg(ICM42688_GYRO_CONFIG0);//page73
//        reg_val |= (GFS_1000DPS << 5);   //量程 ±1000dps
//        reg_val |= (GODR_50Hz);     //输出速率 50HZ
//        icm42688_write_reg(ICM42688_GYRO_CONFIG0, reg_val);

//        icm42688_write_reg(ICM42688_REG_BANK_SEL, 0x00);
//        reg_val = icm42688_read_reg(ICM42688_PWR_MGMT0); //读取PWR—MGMT0当前寄存器的值(page72)
//        reg_val &= ~(1 << 5);//使能温度测量
//        reg_val |= ((3) << 2);//设置GYRO_MODE  0:关闭 1:待机 2:预留 3:低噪声
//        reg_val |= (3);//设置ACCEL_MODE 0:关闭 1:关闭 2:低功耗 3:低噪声
//        icm42688_write_reg(ICM42688_PWR_MGMT0, reg_val);
//        ICM42688DelayMs(1); //操作完PWR—MGMT0寄存器后 200us内不能有任何读写寄存器的操作

//        return 0;
//    }
//    return -1;
//}
///*******************************************************************************
//* 名    称： bsp_Icm42688Init
//* 功    能： Icm42688 传感器初始化
//* 入口参数： 无
//* 出口参数： 0: 初始化成功  其他值: 初始化失败
//* 作　　者： Baxiange
//* 创建日期： 2022-07-25
//* 修    改：
//* 修改日期：
//* 备    注：
//*******************************************************************************/
//int8_t bsp_Icm42688Init(void)
//{
////    bsp_IcmSpixCsInit();
////		 SPI_Init(); //hal库已经硬件初始化了

//    return(bsp_Icm42688RegCfg());

//}

///*******************************************************************************
//* 名    称： bsp_IcmGetTemperature
//* 功    能： 读取Icm42688 内部传感器温度
//* 入口参数： 无
//* 出口参数： 无
//* 作　　者： Baxiange
//* 创建日期： 2022-07-25
//* 修    改：
//* 修改日期：
//* 备    注： datasheet page62
//*******************************************************************************/
//int8_t bsp_IcmGetTemperature(int16_t* pTemp)
//{
//    uint8_t buffer[2] = {0};

//    icm42688_read_regs(ICM42688_TEMP_DATA1, buffer, 2);

//    *pTemp = (int16_t)(((int16_t)((buffer[0] << 8) | buffer[1])) / 132.48 + 25);
//    return 0;
//}

///*******************************************************************************
//* 名    称： bsp_IcmGetAccelerometer
//* 功    能： 读取Icm42688 加速度的值
//* 入口参数： 三轴加速度的值
//* 出口参数： 无
//* 作　　者： Baxiange
//* 创建日期： 2022-07-25
//* 修    改：
//* 修改日期：
//* 备    注： datasheet page62
//*******************************************************************************/
//int8_t bsp_IcmGetAccelerometer(icm42688RawData_t* accData)
//{
//    uint8_t buffer[6] = {0};

//    icm42688_read_regs(ICM42688_ACCEL_DATA_X1, buffer, 6);

//    accData->x = ((uint16_t)buffer[0] << 8) | buffer[1];
//    accData->y = ((uint16_t)buffer[2] << 8) | buffer[3];
//    accData->z = ((uint16_t)buffer[4] << 8) | buffer[5];

//    accData->x = (int16_t)(accData->x * accSensitivity);
//    accData->y = (int16_t)(accData->y * accSensitivity);
//    accData->z = (int16_t)(accData->z * accSensitivity);

//    return 0;
//}

///*******************************************************************************
//* 名    称： bsp_IcmGetGyroscope
//* 功    能： 读取Icm42688 陀螺仪的值
//* 入口参数： 三轴陀螺仪的值
//* 出口参数： 无
//* 作　　者： Baxiange
//* 创建日期： 2022-07-25
//* 修    改：
//* 修改日期：
//* 备    注： datasheet page63
//*******************************************************************************/
//int8_t bsp_IcmGetGyroscope(icm42688RawData_t* GyroData)
//{
//    uint8_t buffer[6] = {0};

//    icm42688_read_regs(ICM42688_GYRO_DATA_X1, buffer, 6);

//    GyroData->x = ((uint16_t)buffer[0] << 8) | buffer[1];
//    GyroData->y = ((uint16_t)buffer[2] << 8) | buffer[3];
//    GyroData->z = ((uint16_t)buffer[4] << 8) | buffer[5];

//    GyroData->x = (int16_t)(GyroData->x * gyroSensitivity);
//    GyroData->y = (int16_t)(GyroData->y * gyroSensitivity);
//    GyroData->z = (int16_t)(GyroData->z * gyroSensitivity);
//    return 0;
//}

///*******************************************************************************
//* 名    称： bsp_IcmGetRawData
//* 功    能： 读取Icm42688加速度陀螺仪数据
//* 入口参数： 六轴
//* 出口参数： 无
//* 作　　者： Baxiange
//* 创建日期： 2022-07-25
//* 修    改：
//* 修改日期：
//* 备    注： datasheet page62,63
//*******************************************************************************/
//uint8_t INT_STATUS_valu,INT_STATUS_valu1,INT_STATUS_valu2,INT_SOURCE0_valu,INT_CONFIG0_valu;
//int8_t bsp_IcmGetRawData(IMU_Data_t* ICM42688_temp)
//{
//    uint8_t buffer[12] = {0};
//		static int16_t icm42688_raw_temp;
////    INT_STATUS_valu = icm42688_read_reg(ICM42688_INT_STATUS);
////    INT_STATUS_valu1 = icm42688_read_reg(ICM42688_INT_STATUS);
//    icm42688_read_regs(ICM42688_ACCEL_DATA_X1, buffer, 12);

//    icm42688_raw_temp  = (int16_t)((buffer[0] << 8)  | buffer[1]);
//		ICM42688_temp->Accel[0]= icm42688_raw_temp * accSensitivity;
//		
//    icm42688_raw_temp  = (int16_t)((buffer[2] << 8)  | buffer[3]);
//		ICM42688_temp->Accel[1] = icm42688_raw_temp* accSensitivity;

//    icm42688_raw_temp  = (int16_t)((buffer[4] << 8)  | buffer[5]);
//		ICM42688_temp->Accel[2] = icm42688_raw_temp* accSensitivity;

//    icm42688_raw_temp = (int16_t)((buffer[6] << 8)  | buffer[7]);
//		ICM42688_temp->Gyro[0] = icm42688_raw_temp* gyroSensitivity;
//		
//    icm42688_raw_temp = (int16_t)((buffer[8] << 8)  | buffer[9]);
//		ICM42688_temp->Gyro[1]= icm42688_raw_temp * gyroSensitivity;

//    icm42688_raw_temp = (int16_t)((buffer[10] << 8) | buffer[11]);
//    ICM42688_temp->Gyro[2] = icm42688_raw_temp * gyroSensitivity;
////,测量零漂的时候开
//		if(ICM42688.num>8000)
//		{		
//			ICM42688_temp->num=0;
//      ICM42688_temp->AccelScale=0;
//		  ICM42688_temp->GyroOffset[0]=0;
//		  ICM42688_temp->GyroOffset[1]=0;
//		  ICM42688_temp->GyroOffset[2]=0;
//		}
//    ICM42688_temp->AccelScale+=sqrt(pow(ICM42688_temp->Accel[0],2)+pow(ICM42688_temp->Accel[1],2)+pow(ICM42688_temp->Accel[2],2));
//		ICM42688_temp->GyroOffset[0]+=ICM42688_temp->Gyro[0];
//		ICM42688_temp->GyroOffset[1]+=ICM42688_temp->Gyro[1];
//		ICM42688_temp->GyroOffset[2]+=ICM42688_temp->Gyro[2];
//		
//		ICM42688_temp->num++;
//		
//		ICM42688_temp->gNorm= ICM42688_temp->AccelScale/ICM42688_temp->num;
//		ICM42688_temp->GyroOffset_now[0]=ICM42688_temp->GyroOffset[0]/ICM42688_temp->num;
//		ICM42688_temp->GyroOffset_now[1]=ICM42688_temp->GyroOffset[1]/ICM42688_temp->num;
//		ICM42688_temp->GyroOffset_now[2]=ICM42688_temp->GyroOffset[2]/ICM42688_temp->num;

//    return 0;
//}

//// 较准零飘
//void Calibrate_MPU_Offset(IMU_Data_t *icm42688)
//{
//    static float startTime;
//    static uint16_t CaliTimes = 6000; // 需要足够多的数据才能得到有效陀螺仪零偏校准结果
//    uint8_t buf[12] = {0};
//    int16_t icm42688_raw_temp;
//    float gyroMax[3], gyroMin[3];
//    float gNormTemp, gNormMax, gNormMin;

//    startTime = DWT_GetTimeline_s();
//    do
//    {
//        if (DWT_GetTimeline_s() - startTime > 10)
//        {
//            // 校准超时
//            icm42688->GyroOffset[0] = GxOFFSET;
//            icm42688->GyroOffset[1] = GyOFFSET;
//            icm42688->GyroOffset[2] = GzOFFSET;
//            icm42688->gNorm = gNORM;
//            icm42688->TempWhenCali = 40;
//            break;
//        }
//        DWT_Delay(0.005);
//        icm42688->gNorm = 0;
//        icm42688->GyroOffset[0] = 0;
//        icm42688->GyroOffset[1] = 0;
//        icm42688->GyroOffset[2] = 0;

//        for (uint16_t i = 0; i < CaliTimes; i++)
//        {
//					  icm42688_read_regs(ICM42688_ACCEL_DATA_X1, buf, 12);

//            icm42688_raw_temp = (int16_t)((buf[0]) << 8) | buf[1];
//            icm42688->Accel[0] = icm42688_raw_temp * accSensitivity;
//            icm42688_raw_temp = (int16_t)((buf[2]) << 8) | buf[3];
//            icm42688->Accel[1] = icm42688_raw_temp * accSensitivity;
//            icm42688_raw_temp = (int16_t)((buf[4]) << 8) | buf[5];
//            icm42688->Accel[2] = icm42688_raw_temp * accSensitivity;
//					
//            gNormTemp = sqrtf(icm42688->Accel[0] * icm42688->Accel[0] +
//                              icm42688->Accel[1] * icm42688->Accel[1] +
//                              icm42688->Accel[2] * icm42688->Accel[2]);
//            icm42688->gNorm += gNormTemp;
//					
////					  icm42688_read_regs(ICM42688_GYRO_DATA_X1, buf, 6);

//						icm42688_raw_temp = (int16_t)((buf[6]) << 8) | buf[7];
//						icm42688->Gyro[0] = icm42688_raw_temp * gyroSensitivity;
//						icm42688->GyroOffset[0] += icm42688->Gyro[0];
//					
//						icm42688_raw_temp = (int16_t)((buf[8]) << 8) | buf[9];
//						icm42688->Gyro[1] = icm42688_raw_temp * gyroSensitivity;
//						icm42688->GyroOffset[1] += icm42688->Gyro[1];
//						
//						icm42688_raw_temp = (int16_t)((buf[10]) << 8) | buf[11];
//						icm42688->Gyro[2] = icm42688_raw_temp * gyroSensitivity;
//						icm42688->GyroOffset[2] += icm42688->Gyro[2];

//            // 记录数据极差
//            if (i == 0)
//            {
//                gNormMax = gNormTemp;
//                gNormMin = gNormTemp;
//                for (uint8_t j = 0; j < 3; j++)
//                {
//                    gyroMax[j] = icm42688->Gyro[j];
//                    gyroMin[j] = icm42688->Gyro[j];
//                }
//            }
//            else
//            {
//                if (gNormTemp > gNormMax)
//                    gNormMax = gNormTemp;
//                if (gNormTemp < gNormMin)
//                    gNormMin = gNormTemp;
//                for (uint8_t j = 0; j < 3; j++)
//                {
//                    if (icm42688->Gyro[j] > gyroMax[j])
//                        gyroMax[j] = icm42688->Gyro[j];
//                    if (icm42688->Gyro[j] < gyroMin[j])
//                        gyroMin[j] = icm42688->Gyro[j];
//                }
//            }

//            // 数据差异过大认为收到外界干扰，需重新校准
//            gNormDiff = gNormMax - gNormMin;
//            for (uint8_t j = 0; j < 3; j++)
//                gyroDiff[j] = gyroMax[j] - gyroMin[j];
//            if (gNormDiff > 0.5f ||
//                gyroDiff[0] > 0.15f ||
//                gyroDiff[1] > 0.15f ||
//                gyroDiff[2] > 0.15f)
//                break;
//            DWT_Delay(0.0005);
//        }

//        // 取平均值得到标定结果
//        icm42688->gNorm /=CaliTimes;
//        for (uint8_t i = 0; i < 3; i++)
//            icm42688->GyroOffset_now[i] =icm42688->GyroOffset[i]/CaliTimes;

//        // 记录标定时IMU温度
//				    icm42688_read_regs(ICM42688_TEMP_DATA1, buf, 2);
//				  icm42688_raw_temp = (int16_t)((buf[0] << 8) | (buf[1]));

//        if (icm42688_raw_temp > 1023)
//            icm42688_raw_temp -= 2048;
//        icm42688->TempWhenCali = icm42688_raw_temp * ICM42688_TEMP_FACTOR + ICM42688_TEMP_FACTOR;

//     } while (gNormDiff > 0.5f ||
//             fabsf(icm42688->gNorm - 9.8f) > 0.5f ||
//             gyroDiff[0] > 0.15f ||
//             gyroDiff[1] > 0.15f ||
//             gyroDiff[2] > 0.15f ||
//             fabsf(icm42688->GyroOffset[0]) > 0.01f ||
//             fabsf(icm42688->GyroOffset[1]) > 0.01f ||
//             fabsf(icm42688->GyroOffset[2]) > 0.01f);

//    // 根据标定结果校准加速度计标度因数
//    icm42688->AccelScale = g_HENGYANG / icm42688->gNorm;
////    icm42688->AccelScale = 1;

//}



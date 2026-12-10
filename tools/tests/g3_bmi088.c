#include "bmi088.h"
#include "spi.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static DMA_HandleTypeDef rx_dma,tx_dma;
SPI_HandleTypeDef hspi2={.hdmarx=&rx_dma,.hdmatx=&tx_dma,.ready=1};
uint32_t SystemCoreClock=1000000U,irq;
static uint32_t time_us;
static uint8_t regs[2][128],*dma_rx;
static unsigned sel=2, awake[2], writes, wakes, dma_sensor, aborts;
static bool pc2_closed, deferred_abort;

uint32_t dwt_get_cycles(void){return time_us;}
uint32_t dwt_elapsed_cycles(uint32_t begin){return time_us-begin;}
uint32_t HAL_GetTick(void){return time_us/1000U;}
void HAL_SYSCFG_AnalogSwitchConfig(unsigned pin,int mode){assert(pin==2U && mode==0);pc2_closed=true;}
void HAL_GPIO_WritePin(int port,uint16_t pin,int level)
{
    assert(port==GPIOC);
    unsigned sensor=pin==BMI088_GYRO__SPI_CS_Pin;
    if (level==GPIO_PIN_RESET) {
        assert(sel==2 && pc2_closed);
        sel=sensor;
    } else {
        assert(sel==2 || sel==sensor);
        sel=2;
    }
}

static void read_data(unsigned sensor, unsigned reg, uint8_t *data, unsigned count)
{
    memcpy(data,&regs[sensor][reg],count);
    if (sensor==0 && reg==0x12 && count==6) {
        int16_t val=regs[0][0x6d]==0x0d ? 2500 : -2500;
        for (unsigned i=0;i<3;++i) {
            data[2*i]=(uint8_t)val;
            data[2*i+1]=(uint16_t)val>>8;
        }
    }
}

HAL_StatusTypeDef HAL_SPI_TransmitReceive(SPI_HandleTypeDef *h,const uint8_t *tx,uint8_t *rx,
                                          uint16_t size,uint32_t timeout)
{
    assert(h==&hspi2 && sel<2 && timeout && (tx[0]&0x80U));
    unsigned offset=sel==0 ? 2:1;
    memset(rx,0xff,size);
    if (sel==0 && !awake[0]) { ++awake[0]; return HAL_OK; }
    read_data(sel,tx[0]&0x7f,rx+offset,size-offset);
    return HAL_OK;
}

HAL_StatusTypeDef HAL_SPI_Transmit(SPI_HandleTypeDef *h,const uint8_t *tx,uint16_t size,uint32_t timeout)
{
    assert(h==&hspi2 && sel<2 && timeout && size==2);
    ++writes;
    if (tx[0]==0x7e || tx[0]==0x14) {
        uint8_t id=regs[sel][0];
        memset(regs[sel],0,sizeof(regs[sel]));
        regs[sel][0]=id;
        awake[sel]=0;
    } else if (tx[0]==0x3c) {
        assert(sel==1 && tx[1]==1);
        regs[sel][0x3c]=2;
    } else {
        regs[sel][tx[0]]=tx[1];
    }
    return HAL_OK;
}

HAL_StatusTypeDef HAL_SPI_TransmitReceive_DMA(SPI_HandleTypeDef *h,const uint8_t *tx,uint8_t *rx,uint16_t size)
{
    assert(h==&hspi2 && sel<2 && dma_rx==NULL);
    assert(size==(sel==0 ? 20 : 7) && (uintptr_t)tx%32==0 && (uintptr_t)rx%32==0);
    assert(tx[0]==(sel==0 ? 0x92 : 0x82));
    dma_rx=rx;
    dma_sensor=sel;
    return HAL_OK;
}

static void finish(void)
{
    unsigned offset=dma_sensor==0 ? 2:1;
    read_data(dma_sensor,dma_sensor==0?0x12:2,dma_rx+offset,dma_sensor==0?18:6);
    dma_rx=NULL;
    HAL_SPI_TxRxCpltCallback(&hspi2);
}

HAL_StatusTypeDef HAL_SPI_Abort_IT(SPI_HandleTypeDef *h)
{
    assert(h==&hspi2 && sel==2);
    ++aborts;
    if (deferred_abort) return HAL_OK;
    dma_rx=NULL;
    HAL_SPI_AbortCpltCallback(h);
    return HAL_OK;
}
int HAL_SPI_GetState(SPI_HandleTypeDef *h){return h->ready;}
HAL_DMA_StateTypeDef HAL_DMA_GetState(DMA_HandleTypeDef *h){return h->state;}
static void delay(uint32_t ms){time_us+=ms*1000U;}
static void wake(void){++wakes;}

static void deadline_case(uint32_t begin, uint32_t elapsed, uint32_t thread_lag, bool on_time)
{
    bmi088_stats_t before=bmi088_stats();
    unsigned previous_aborts=aborts;
    bmi088_sample_t sample={.sequence=0};
    time_us=begin;
    HAL_GPIO_EXTI_Callback(BMI088_GYRO__INTERRUPT_Pin);
    assert(!bmi088_poll(&sample) && dma_rx);
    time_us+=elapsed;
    finish();
    time_us+=thread_lag;
    assert(bmi088_poll(&sample)==on_time && sel==2 && !dma_rx);
    assert(aborts==previous_aborts);
    assert(bmi088_stats().timeouts==before.timeouts+!on_time);
    assert(bmi088_stats().lost[BMI088_GYRO]==before.lost[BMI088_GYRO]+!on_time);
    if (on_time) assert(sample.cycles==begin && sample.sensor==BMI088_GYRO);
    else assert(sample.sequence==0);
}

int main(void)
{
    bmi088_register();
    regs[0][0]=0; regs[1][0]=0x0f;
    assert(!bmi088_start(delay,wake) && bmi088_stats().status==BMI088_IDENTIFICATION);
    regs[0][0]=0x1e;
    assert(bmi088_start(delay,wake) && writes>=15);
    assert(regs[0][0x40]==0xab && regs[0][0x41]==1 && regs[0][0x58]==4);
    assert(regs[1][0x10]==0x82 && regs[1][0x15]==0x80);
    regs[0][0x13]=0xc0; /* -16384 counts = -3 g */
    regs[0][0x22]=0xff; regs[0][0x23]=0xe0; /* -1/8 degC */
    regs[1][3]=0x40;
    HAL_GPIO_EXTI_Callback(BMI088_ACCEL__INTERRUPT_Pin);
    ++time_us;
    HAL_GPIO_EXTI_Callback(BMI088_GYRO__INTERRUPT_Pin);
    bmi088_sample_t sample;
    assert(!bmi088_poll(&sample) && dma_sensor==0);
    finish();
    assert(bmi088_poll(&sample) && sample.sensor==BMI088_ACCEL && sample.cycles==time_us-1);
    assert(fabsf(sample.value[0]+3*9.80665f)<1e-5f && sample.temperature==22.875f);
    assert(dma_rx && dma_sensor==1);
    finish();
    assert(bmi088_poll(&sample) && sample.sensor==BMI088_GYRO && sample.sequence==1);
    assert(fabsf(sample.value[0]-8.726646f)<1e-5f);
    HAL_GPIO_EXTI_Callback(BMI088_GYRO__INTERRUPT_Pin);
    assert(!bmi088_poll(&sample));
    ++time_us;
    HAL_GPIO_EXTI_Callback(BMI088_GYRO__INTERRUPT_Pin);
    finish();
    assert(!bmi088_poll(&sample) && bmi088_stats().lost[1]==1);
    HAL_SPI_ErrorCallback(&hspi2);
    assert(!bmi088_poll(&sample) && bmi088_stats().spi_error==1);
    HAL_GPIO_EXTI_Callback(BMI088_GYRO__INTERRUPT_Pin);
    assert(!bmi088_poll(&sample));
    time_us+=2100;
    assert(!bmi088_poll(&sample) && bmi088_stats().timeouts==1);
    assert(wakes>=8 && sel==2);
    puts("PASS BMI088 production BSP: ID, reset/BIST, ACC dummy, register sequence, SI, signed temperature, dual DRDY, overwritten burst, DMA error and timeout");

    deadline_case(time_us+100,1999,0,true);
    deadline_case(time_us+100,2000,0,false);
    deadline_case(time_us+100,2001,0,false);
    deadline_case(time_us+100,2500,0,false);
    deadline_case(time_us+100,1900,5000,true);
    deadline_case(UINT32_MAX-500,1500,5000,true);
    deadline_case(UINT32_MAX-500,2500,0,false);

    unsigned previous_timeouts=bmi088_stats().timeouts;
    deferred_abort=true;
    HAL_GPIO_EXTI_Callback(BMI088_GYRO__INTERRUPT_Pin);
    assert(!bmi088_poll(&sample) && dma_rx);
    time_us+=2000;
    assert(!bmi088_poll(&sample) && sel==2);
    finish(); /* 完成回调来自已申请取消的事务。 */
    ++time_us;
    HAL_GPIO_EXTI_Callback(BMI088_GYRO__INTERRUPT_Pin);
    assert(!bmi088_poll(&sample) && !dma_rx);
    HAL_SPI_AbortCpltCallback(&hspi2);
    HAL_SPI_TxRxCpltCallback(&hspi2); /* 旧完成不能覆盖中止确认。 */
    assert(!bmi088_poll(&sample) && dma_rx);
    HAL_SPI_AbortCpltCallback(&hspi2); /* 旧中止确认不能终结新的事务。 */
    finish();
    assert(bmi088_poll(&sample) && sample.cycles==time_us);
    assert(bmi088_stats().timeouts==previous_timeouts+1);
    puts("PASS BMI088 completion IRQ deadline: 1999/2000/2001/2500 us, late thread, DWT wrap, old completion and abort events");
}

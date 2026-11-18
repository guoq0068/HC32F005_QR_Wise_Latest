#ifndef __RC522_FUNCTION_H
#define	__RC522_FUNCTION_H

#include "string.h"
#include "rc522_config.h"
#include <stdint.h>
#include <ddl.h>
#include "hc32f005.h"
#include "core_cm0plus.h"
//#include "delay.h"
//#include "USART.h"
//#include "key.h"
//#include "led.h"
//#include "beep.h"

#ifndef __nop
  #define __nop() __asm("NOP")
#endif

extern int exti_t;
extern float buffer;

typedef uint8_t u8;
typedef uint32_t u32;

#define   macRC522_DELAY()  delay10us(1)
#define          macDummy_Data              0x00


void             PcdReset                   ( void );                       //复位
void             M500PcdConfigISOType       ( u8 type );                    //工作方式
char             PcdRequest                 ( u8 req_code, u8 * pTagType ); //寻卡
char             PcdAnticoll                ( u8 * pSnr);                   //读卡号
void                    SysTick_Init                            ( void );
void                    TimingDelay_Decrement                   ( void );
char PcdRead ( u8 ucAddr, u8 * pData );//读卡
char PcdWrite ( u8 ucAddr, u8 * pData );//写卡
char PcdAuthState ( u8 ucAuth_mode, u8 ucAddr, u8 * pKey, u8 * pSnr );//验证卡片密码
char PcdSelect ( u8 * pSnr );//选卡
char PcdValue(unsigned char dd_mode,unsigned char addr,unsigned char *pValue);//扣款和充值
char PcdBakValue(unsigned char sourceaddr, unsigned char goaladdr);//备份钱包
char PcdHalt( void );//命令卡休眠
void CZ(void);
void Clear_Money(void);
void XF(void);
void CS(void);

/* Check_By_Writing_Block0 的检测结果分类，避免把"无法判定"当成"原厂卡" */
#define CARD_PROBE_SKIPPED   0   /* 认证失败/读失败，无法判定，不能当作原厂卡 */
#define CARD_PROBE_READONLY  1   /* 认证成功但 block0 写不进去：原厂卡(OTP 写保护)特征 */
#define CARD_PROBE_WRITABLE  2   /* block0 真被改写且回读一致：复制卡(CUID/Gen2) */

/* ===== 滚码模式配置 =====
 * RC522_GUNMA_MODE      1 = 已配置滚码设备号(gGunmaSetting.gunmaDeviceId != 0)时，
 *                           CS() 只做滚码验证，跳过全部克隆检测（写测试 + 0x40/0x43 后门探测），
 *                           滚码失败由 DealWithNewGunma 自己上报，不补跑克隆检测。
 *                        0 = 关闭该优化，恢复"先克隆检测再滚码"的老流程。
 * RC522_GUNMA_SKIP_CLONE 1 = 滚码模式下连 7 位 UID / CPU 卡拦截也一起跳过（最快）。
 *                        0 = 保留这两处拦截（都是单次寻卡响应，几乎不耗时）。 */
#define RC522_GUNMA_MODE        1
#define RC522_GUNMA_SKIP_CLONE  1

uint8_t Check_By_Writing_Block0 ( u8 * pUID ); //写 Block0 探测 CUID/Gen2 复制卡
uint8_t Check_Is_CloneCard     ( u8 * pSnr );  //0x40/0x43 后门探测 Gen1A 魔术卡
uint8_t Safe_Write_UID_Backdoor( void );       //改写后门卡 UID（带回读验证）

#endif /* __RC522_FUNCTION_H */


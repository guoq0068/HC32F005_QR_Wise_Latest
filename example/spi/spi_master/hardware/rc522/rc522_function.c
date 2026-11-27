#include "rc522_function.h"
#include "spi.h"
#include "guic_gunma.h"
#include "wdt.h"



unsigned char  data1[16] = { 0x01,0x00,0x00,0x00,0xFE,0xFF,0xFF,0xFF,0x01,0x00,0x00,0x00,0x01,0xFE,0x01,0xFE };//写金额
//M1卡的某一块写为如下格式，则该块为钱包，可接收扣款和充值命令
//4字节金额（低字节在前）＋4字节金额取反＋4字节金额＋1字节块地址＋1字节块地址取反＋1字节块地址＋1字节块地址取反 
unsigned char  data2[4] = { 0x01,0,0,0 };//充值金额
/* 扇区密钥：扇区 0 与其它扇区各用一组。
 * 原为全 0xFFFFFFFF，现按卡实际密钥改为下面两组。 */
unsigned char  Sector0Key[6] = { 0xA0, 0xA1, 0xA2, 0xA3, 0xA4, 0xA5 };
unsigned char  DefaultKey[6] = { 0xD3, 0xF7, 0xD3, 0xF7, 0xD3, 0xF7 };
unsigned char  AllFFKey[6] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };

/* 卡类型标志：由 Check_By_Writing_Block0 在探测块 0 时确定。
 *   0 = 尚未探测
 *   1 = 扇区 0 密钥为全 0xFFFFFFFF —— 所有扇区均用 AllFFKey（老卡）
 *   2 = 扇区 0 密钥为 A0A1A2A3A4A5 —— 扇区 0 用 Sector0Key，
 *       其余扇区用 DefaultKey(D3F7D3F7D3F7)（新卡） */
unsigned char  g_cardKeyMode = 0;
/* Check_By_Writing_Block0 的检测结果分类：
 *   CARD_PROBE_SKIPPED  = 认证失败/读失败，无法判定（不能当作原厂卡）
 *   CARD_PROBE_READONLY = 已认证成功但 block0 写不进去（原厂卡 OTP 写保护特征）
 *   CARD_PROBE_WRITABLE = block0 真被改写且回读一致（CUID / Gen2）
 * CS() 用它决定是否继续做后门探测，以及上报哪个非法卡子码。 */
static uint8_t g_cardWriteProbe = CARD_PROBE_SKIPPED;
unsigned char g_ucTempbuf[32];    //备份的钱包
unsigned char status, i;
unsigned int temp;


static enum { STATE_SCAN, STATE_WAIT_FEEDBACK, STATE_COOLDOWN } current_state = STATE_SCAN;
static uint8_t active_uid[5] = { 0 };
static volatile uint32_t wait_start_tick = 0;

/* 同一张卡去重（防止卡放在读头上被连续识别、连续播报）：
 *
 * 判据 = 「卡片是否真的离开了射频场」，而不是单次读不到：
 *   - 读卡过程中 PcdRequest 单次失败非常常见（卡片处于 ACTIVE 态、
 *     天线临界位置等），单次失败绝不能视为卡已离开；
 *   - 只有连续 CARD_GONE_FAIL_CNT 次读不到，才判定卡已离开并释放去重状态，
 *     卡片再次靠近时立即重新处理；
 *   - 另设 CARD_SUPPRESS_MAX_TICK 封顶，防止极端情况下（卡一直不稳定地
 *     被读到）去重状态永远不释放、导致再也刷不上卡。
 *
 * 成功与失败都会调用 CardMarkReported()：同一张卡在流程中可能交替产生
 * 成功/失败结果，若只抑制成功，卡放读头上会出现「成功-失败-成功」交替播报。 */
#define CARD_GONE_FAIL_CNT        80u     /* 连续读不到 80 次(~0.8s)才算离开 */
#define CARD_SUPPRESS_MAX_TICK    25700u  /* 封顶 25700 tick ≈ 30000ms ，仅极端保底 */
static uint8_t  g_lastSeenUID[4]     = { 0 };  /* 最后一次上报的 UID */
static uint8_t  g_lastSeenValid      = 0;      /* g_lastSeenUID 是否有效 */
static uint8_t  g_goneFailCnt        = 0;      /* 连续读不到卡的次数 */
static uint32_t g_suppressStartTick  = 0;      /* 进入去重状态的时刻（封顶用） */

float buffer = 0;

int exti_t = 1;

uint32_t Get_SysTick(void);
char PcdComMF522(u8 ucCommand, u8* pInData, u8 ucInLenByte, u8* pOutData, u32* pOutLenBit);
u8*  GetCardKey(u8 ucAddr);
char PcdHalt(void);
char PcdRequest(u8 ucReq_code, u8* pTagType);
char PcdAnticoll(u8* pSnr);
char PcdSelect(u8* pSnr);
void PcdAntennaOff(void);
void PcdAntennaOn(void);
char RebuildCardSession(u8* pSnr);
char ProbeSector0Key(u8* pUID);
void Rc522SelfRecover(void);
void CalulateCRC(u8* pIndata, u8 ucLen, u8* pOutData);

extern GunMaSettingType gGunmaSetting;

typedef struct __IC_NODE__ {
	uint16_t  gunma_device_id;
	uint8_t   gunma;      // 最新滚码
	uint8_t   gunma_old;  // 上一次滚码(双滚码容错方案)
} IC_NODE_TYPE;

typedef struct __IC_BLOCK__ {
	IC_NODE_TYPE  nodes[4];
} IC_BLOCK_TYPE;

typedef struct __IC_SECTOR__ {
	IC_BLOCK_TYPE  block[4];
} IC_SECTOR_TYPE;

IC_SECTOR_TYPE gIcSectorBuf = { 0 };
/*
 * 函数名：SPI_RC522_SendByte
 * 描述  ：向RC522发送1 Byte 数据
 * 输入  ：byte，要发送的数据
 * 返回  : RC522返回的数据
 * 调用  ：内部调用
 */
void SPI_RC522_SendByte(u8 byte) {
	Spi_SetCS(M0P_SPI, FALSE);
	//while(Spi_GetStatus(M0P_SPI, SpiIf) == FALSE);
	Spi_SendData(M0P_SPI, byte);
	//delay(5);
	while (Spi_GetStatus(M0P_SPI, SpiIf) == FALSE) {}; //等待发送完成
	///< 结束通信
	Spi_SetCS(M0P_SPI, TRUE);

}


/*
 * 函数名：SPI_RC522_ReadByte
 * 描述  ：从RC522发送1 Byte 数据
 * 输入  ：无
 * 返回  : RC522返回的数据
 * 调用  ：内部调用
 */
u8 SPI_RC522_ReadByte(void) {
	u8 counter;
	u8 SPI_Data;
	Spi_SetCS(M0P_SPI, FALSE);
	//while(Spi_GetStatus(M0P_SPI, SpiIf) == FALSE);//等待接收缓冲器非空
	SPI_Data = Spi_ReceiveData(M0P_SPI);  //读取接收到的数据
	Spi_SetCS(M0P_SPI, TRUE);

	return SPI_Data;

}


/*
 * 函数名：ReadRawRC
 * 描述  ：读RC522寄存器
 * 输入  ：ucAddress，寄存器地址
 * 返回  : 寄存器的当前值
 * 调用  ：内部调用
 */
u8 ReadRawRC(u8 ucAddress) {
	u8 ucAddr, ucReturn;


	ucAddr = ((ucAddress << 1) & 0x7E) | 0x80;

	//macRC522_CS_Enable();
	Spi_SetCS(M0P_SPI, FALSE);

	Spi_SendData(M0P_SPI, ucAddr);
	// 等待传输完成（发送+接收）
	while (Spi_GetStatus(M0P_SPI, SpiIf) == FALSE);
	// 读取接收缓冲区（虽然是无效数据，但必须读，避免溢出）
	ucReturn = Spi_ReceiveData(M0P_SPI);

	// --------------------- 发送空字节并接收寄存器值（第二个字节） ---------------------
	// 先等待发送缓冲区为空，再发送（关键修复2）
	//while (Spi_GetStatus(M0P_SPI, SpiTxEmpty) == FALSE);
	Spi_SendData(M0P_SPI, 0); // 发送空字节，触发RC522返回寄存器值
	// 等待传输完成
	while (Spi_GetStatus(M0P_SPI, SpiIf) == FALSE);
	// 读取真正的寄存器值
	ucReturn = Spi_ReceiveData(M0P_SPI);


	Spi_SetCS(M0P_SPI, TRUE);


	return ucReturn;


}


/*
 * 函数名：WriteRawRC
 * 描述  ：写RC522寄存器
 * 输入  ：ucAddress，寄存器地址
 *         ucValue，写入寄存器的值
 * 返回  : 无
 * 调用  ：内部调用
 */
void WriteRawRC(u8 ucAddress, u8 ucValue) {
	u8 ucAddr;


	ucAddr = (ucAddress << 1) & 0x7E;
	//macRC522_CS_Enable();
	Spi_SetCS(M0P_SPI, FALSE);
	// delay10us(1);
	Spi_SendData(M0P_SPI, ucAddr);
	while (Spi_GetStatus(M0P_SPI, SpiIf) == FALSE) {}; //等待发送完成
	Spi_ReceiveData(M0P_SPI);
	///< 结束通信


	Spi_SendData(M0P_SPI, ucValue);
	while (Spi_GetStatus(M0P_SPI, SpiIf) == FALSE) {}; //等待发送完成
	Spi_ReceiveData(M0P_SPI);
	///< 结束通信	
	Spi_SetCS(M0P_SPI, TRUE);
	//macRC522_CS_Disable();	


}


/*
 * 函数名：SetBitMask
 * 描述  ：对RC522寄存器置位
 * 输入  ：ucReg，寄存器地址
 *         ucMask，置位值
 * 返回  : 无
 * 调用  ：内部调用
 */
void SetBitMask(u8 ucReg, u8 ucMask) {
	u8 ucTemp;


	ucTemp = ReadRawRC(ucReg);

	WriteRawRC(ucReg, ucTemp | ucMask);         // set bit mask


}


/*
 * 函数名：ClearBitMask
 * 描述  ：对RC522寄存器清位
 * 输入  ：ucReg，寄存器地址
 *         ucMask，清位值
 * 返回  : 无
 * 调用  ：内部调用
 */
void ClearBitMask(u8 ucReg, u8 ucMask) {
	u8 ucTemp;


	ucTemp = ReadRawRC(ucReg);

	WriteRawRC(ucReg, ucTemp & (~ucMask));  // clear bit mask


}



/*
 * 函数名：PcdAntennaOn
 * 描述  ：开启天线
 * 输入  ：无
 * 返回  : 无
 * 调用  ：内部调用
 */
void PcdAntennaOn(void) {
	u8 uc;

	uc = ReadRawRC(TxControlReg);
	DEBUG("uc is %d", uc);
	if (!(uc & 0x03))
		SetBitMask(TxControlReg, 0x03);


}


/*
 * 函数名：PcdAntennaOff
 * 描述  ：关闭天线
 * 输入  ：无
 * 返回  : 无
 * 调用  ：内部调用
 */
void PcdAntennaOff(void) {
	ClearBitMask(TxControlReg, 0x03);


}


/**
 * @brief  微秒级延时函数
 * @param  u32Us 延时的微秒数
 * @note   基于 24MHz 主频计算，主频不同需调整循环次数
 */
void Delay_us(uint32_t u32Us) {
	// 24MHz 下，1us 大约执行 24 个时钟周期
	// while 循环包含判断和自减，大约占用 3~4 个周期
	// 因此这里设置为 6~8 左右比较接近 1us
	uint32_t u32Count = u32Us * 8;

	while (u32Count--) {
		__nop(); // 保证编译器不优化掉空循环
	}

}

/*
 * 函数名：PcdReset
 * 描述  ：复位RC522
 * 输入  ：无
 * 返回  : 无
 * 调用  ：外部调用
 */
void PcdReset(void) {
	macRC522_Reset_Disable();

	Delay_us(1);
	delay1ms(10);

	macRC522_Reset_Enable();

	Delay_us(1);
	delay1ms(50);

	macRC522_Reset_Disable();
	delay1ms(50);
	Delay_us(1);

	WriteRawRC(CommandReg, 0x0f);

	u8 temp = ReadRawRC(CommandReg);
	DEBUG("temp value 1 %02x", temp);
	while (temp & 0x10) {
		temp = ReadRawRC(CommandReg);
		DEBUG("temp value 2 %02x", temp);

	};

	Delay_us(1);
	delay1ms(50);



	WriteRawRC(ModeReg, 0x3D);            //定义发送和接收常用模式 和Mifare卡通讯，CRC初始值0x6363

	WriteRawRC(TReloadRegL, 30);          //16位定时器低位  


	WriteRawRC(TReloadRegH, 0);			     //16位定时器高位

	WriteRawRC(TModeReg, 0x8D);				   //定义内部定时器的设置

	WriteRawRC(TPrescalerReg, 0x3E);			 //设置定时器分频系数

	WriteRawRC(TxAutoReg, 0x40);				   //调制发送信号为100%ASK	

	/*
	WriteRawRC(TxControlReg, 0x83);

	temp = ReadRawRC(VersionReg);
	DEBUG("versionReg value is %02x", temp); */
}

u8 gc_ver = 0;
/*
 * 函数名：M500PcdConfigISOType
 * 描述  ：设置RC522的工作方式
 * 输入  ：ucType，工作方式
 * 返回  : 无
 * 调用  ：外部调用
 */
void M500PcdConfigISOType(u8 ucType) {
	uint8_t ver;

	if (ucType == 'A')                     //ISO14443_A
	{
		ClearBitMask(Status2Reg, 0x08);

		WriteRawRC(ModeReg, 0x3D);//3F

		WriteRawRC(RxSelReg, 0x86);//84

		WriteRawRC(RFCfgReg, 0x7F);   //4F

		WriteRawRC(TReloadRegL, 30);//tmoLength);// TReloadVal = 'h6a =tmoLength(dec) 

		WriteRawRC(TReloadRegH, 0);

		WriteRawRC(TModeReg, 0x8D);

		WriteRawRC(TPrescalerReg, 0x3E);

		Delay_us(2);
		delay1ms(10);
		PcdAntennaOff();

		delay1ms(10);
		PcdAntennaOn();//开天线

		delay1ms(10);


	}


}


/*
 * 函数名：PcdComMF522
 * 描述  ：通过RC522和ISO14443卡通讯
 * 输入  ：ucCommand，RC522命令字
 *         pInData，通过RC522发送到卡片的数据
 *         ucInLenByte，发送数据的字节长度
 *         pOutData，接收到的卡片返回数据
 *         pOutLenBit，返回数据的位长度
 * 返回  : 状态值
 *         = MI_OK，成功
 * 调用  ：内部调用
 */
char PcdComMF522(u8 ucCommand, u8* pInData, u8 ucInLenByte, u8* pOutData, u32* pOutLenBit) {
	char cStatus = MI_ERR;
	u8 ucIrqEn = 0x00;
	u8 ucWaitFor = 0x00;
	u8 ucLastBits;
	u8 ucN;
	u32 ul;


	switch (ucCommand) {
	case PCD_AUTHENT:		//Mifare认证
		ucIrqEn = 0x12;		//允许错误中断请求ErrIEn  允许空闲中断IdleIEn
		ucWaitFor = 0x10;		//认证寻卡等待时候 查询空闲中断标志位
		break;

	case PCD_TRANSCEIVE:		//接收发送 发送接收
		ucIrqEn = 0x77;		//允许TxIEn RxIEn IdleIEn LoAlertIEn ErrIEn TimerIEn
		ucWaitFor = 0x30;		//寻卡等待时候 查询接收中断标志位与 空闲中断标志位
		break;

	default:
		break;

	}

	WriteRawRC(ComIEnReg, ucIrqEn | 0x80);		//IRqInv置位管脚IRQ与Status1Reg的IRq位的值相反 
	ClearBitMask(ComIrqReg, 0x80);			//Set1该位清零时，CommIRqReg的屏蔽位清零
	WriteRawRC(CommandReg, PCD_IDLE);		//写空闲命令
	SetBitMask(FIFOLevelReg, 0x80);			//置位FlushBuffer清除内部FIFO的读和写指针以及ErrReg的BufferOvfl标志位被清除

	for (ul = 0; ul < ucInLenByte; ul++)
		WriteRawRC(FIFODataReg, pInData[ul]);    		//写数据进FIFOdata

	WriteRawRC(CommandReg, ucCommand);					//写命令

	Wdt_Feed();
	if (ucCommand == PCD_TRANSCEIVE)
		SetBitMask(BitFramingReg, 0x80);  				//StartSend置位启动数据发送 该位与收发命令使用时才有效

	/* 等待轮数（仅软件轮询，不是 RC522 内部定时器）：
	 * 每轮至少 2 次 SPI（读 ComIrqReg），SPI=12MHz 时约 2.5us/轮。
	 * 寻卡（单字节 TRANSCEIVE，如 REQA 0x52）在静电扰动、卡片刚入场时
	 * 响应会变慢，单独放宽到 4000 轮（约 10ms）；其余保持 2500 轮（约 6ms），
	 * 因为 M1 认证最长约 10ms，再小会偶发失败。
	 * 若把 SPI 改回 Div4/Div8，需要按比例把这两个值调大。 */
	if ((ucCommand == PCD_TRANSCEIVE) && (ucInLenByte == 1)) {
		ul = 4000;      /* 寻卡：留足抗扰余量 */
	} else {
		ul = 2500;      /* 认证 / 读写块 / 防冲撞 / 选卡 */
	}

	do 														//认证 与寻卡等待时间	
	{
		ucN = ReadRawRC(ComIrqReg);							//查询事件中断
		ul--;
	} while ((ul != 0) && (!(ucN & 0x01)) && (!(ucN & ucWaitFor)));		//退出条件i=0,定时器中断，与写空闲命令
	Wdt_Feed();
	ClearBitMask(BitFramingReg, 0x80);					//清理允许StartSend位


	if (ul != 0) {
		u8 temp = ReadRawRC(ErrorReg);


		if (!(temp & 0x1B))			//读错误标志寄存器BufferOfI CollErr ParityErr ProtocolErr
		{

			cStatus = MI_OK;

			if (ucN & ucIrqEn & 0x01)					//是否发生定时器中断
				cStatus = MI_NOTAGERR;

			if (ucCommand == PCD_TRANSCEIVE) {
				ucN = ReadRawRC(FIFOLevelReg);			//读FIFO中保存的字节数

				ucLastBits = ReadRawRC(ControlReg) & 0x07;	//最后接收到得字节的有效位数

				if (ucLastBits)
					*pOutLenBit = (ucN - 1) * 8 + ucLastBits;   	//N个字节数减去1（最后一个字节）+最后一位的位数 读取到的数据总位数
				else
					*pOutLenBit = ucN * 8;   					//最后接收到的字节整个字节有效

				if (ucN == 0)
					ucN = 1;

				if (ucN > MAXRLEN)
					ucN = MAXRLEN;

				for (ul = 0; ul < ucN; ul++)
					pOutData[ul] = ReadRawRC(FIFODataReg);

			}

		}

		else {
			//DEBUG("error reg %02x\n", temp);
			cStatus = MI_ERR;
		}
	}

	SetBitMask(ControlReg, 0x80);           // stop timer now
	WriteRawRC(CommandReg, PCD_IDLE);


	return cStatus;


}

/**
 * @brief 识别是否为后门（魔术）卡：M1 Gen1A 的 0x40/0x43 后门指令
 *
 * 判定标准必须收紧，否则普通卡会被误判成复制卡：
 *   - 响应长度必须精确匹配（0x40 回 4 bits，0x43 回 8 bits），不只看字节值；
 *   - 普通卡对 0x40/0x43 是超时无响应，若 FIFO 里残留上一条命令的数据就会读到假的 0x0A，
 *     所以每条命令前都要停止命令并清 FIFO；
 *   - 探测前必须确认卡片处于 ACTIVE 态（重新 REQA + 防冲突 + 选卡），
 *     否则 0x40 的响应语义不可信。
 * 误判代价很大：命中后上层会直接改写卡片 UID，不可逆。
 *
 * @param pSnr 已选中卡片的 4 字节序列号
 * @return 0: 普通卡, 1: 后门卡
 */
uint8_t Check_Is_CloneCard(u8* pSnr) {

	u8 status;
	u8 ucComMF522Buf[MAXRLEN];
	u32 ulLen;
	u8 isClone = 0;

	/* 0. 探测前先把卡片重新激活，保证 0x40 的响应语义可信。
	 *    前面的 Check_By_Writing_Block0 可能已经做过 Halt / RF 复位。 */
	if (RebuildCardSession(pSnr) != MI_OK) {
		DEBUG("clone probe: reactivate fail\n");
		return 0;
	}

	// 1. 强制重置状态，关闭加密和校验
	WriteRawRC(CommandReg, PCD_IDLE);
	WriteRawRC(ComIrqReg, 0x7F);
	WriteRawRC(FIFOLevelReg, 0x80); // 清空FIFO

	ClearBitMask(Status2Reg, 0x08);  // 彻底关掉加密
	WriteRawRC(TxModeReg, 0x00);     // 禁用发送CRC
	WriteRawRC(RxModeReg, 0x00);     // 禁用接收CRC

	// 2. 发送魔术指令 0x40 (必须是 7 bits)
	//    注意：探测非复制卡时，这里一定会 MI_ERR (超时)，这是正常的
	WriteRawRC(BitFramingReg, 0x07);
	ucComMF522Buf[0] = 0x40;
	status = PcdComMF522(PCD_TRANSCEIVE, ucComMF522Buf, 1, ucComMF522Buf, &ulLen);
	// 复制卡回传 0x0A，长度恰为 4 bits
	if (status == MI_OK && ulLen == 4 && (ucComMF522Buf[0] & 0x0F) == 0x0A) {
		isClone = 1;
		goto CLONE_EXIT;
	}

	// 3. 继续尝试 0x43 (8 bits)
	//    0x43 是一条新命令，普通卡同样超时；超时退出时 FIFO 里留着上一条命令的
	//    残留数据，必须先停命令 + 清 FIFO + 清中断，否则残留的 0x0A 会被误认成本次响应。
	WriteRawRC(CommandReg, PCD_IDLE);
	WriteRawRC(FIFOLevelReg, 0x80);
	WriteRawRC(ComIrqReg, 0x7F);
	WriteRawRC(BitFramingReg, 0x00);
	ucComMF522Buf[0] = 0x43;
	status = PcdComMF522(PCD_TRANSCEIVE, ucComMF522Buf, 1, ucComMF522Buf, &ulLen);
	// 复制卡回传 0x0A，长度恰为 8 bits
	if (status == MI_OK && ulLen == 8 && ucComMF522Buf[0] == 0x0A) {
		isClone = 1;
	}

CLONE_EXIT:
	WriteRawRC(CommandReg, PCD_IDLE);
	WriteRawRC(BitFramingReg, 0x00); // 强制回 8 位
	WriteRawRC(FIFOLevelReg, 0x80);  // 清空 FIFO
	ClearBitMask(Status2Reg, 0x08);  // 关掉加密位

	if (isClone) {
		/* 命中后恢复卡片正常会话，避免后续重新激活失败 */
		RebuildCardSession(pSnr);
		DEBUG("clone: backdoor hit\n");
	}
	Wdt_Feed();
	return isClone;
}

/**
 * @brief 安全修改后门卡的 UID
 * @param pNewUID: 4字节新UID
 * @return 1: 成功, 0: 失败
 */
uint8_t Safe_Write_UID_Backdoor() {
	u8 status;
	u8 ucBuf[MAXRLEN];
	u32 ulLen;
	u8 old_block0[18] = { 0 };
	u8 i;

	// --- 第一步：获取原始 Block 0 数据 ---
	// 注意：后门卡在发送魔术序列后可以直接读取 Block 0 而无需认证

	status = PcdRead(0, old_block0);
	//DEBUG("safe status  3 %d  %02X %02X %02X %02X\n", status, old_block0[0], old_block0[1], old_block0[2], old_block0[3]);
	if (status != MI_OK) return 0;

	// --- 第二步：构造新的 Block 0 ---
	// 保留原始 block0 的后 11 字节（厂商信息、SAK 等）
	// 只修改前 4 字节 UID 和第 5 字节 BCC

	PcdAnticoll(old_block0); // 重新防冲突（可选，增加稳定性）
	PcdSelect(old_block0);   // 必须重新选中卡片！
	old_block0[0] = old_block0[0] + 1;
	//old_block0[1] = pNewUID[1];
	//old_block0[2] = pNewUID[2];
	//old_block0[3] = pNewUID[3];
	old_block0[4] = (old_block0[0] ^ old_block0[1] ^ old_block0[2] ^ old_block0[3]) & 0xff; // 核心：计算BCC
	CalulateCRC(old_block0, 16, &old_block0[16]);

	// --- 第三步：再次触发后门写模式 ---
	// 很多卡片在 Read 后需要重新发送魔术序列才能开启 Write
	WriteRawRC(CommandReg, PCD_IDLE);
	WriteRawRC(BitFramingReg, 0x00);
	WriteRawRC(TxModeReg, 0x00); // 确保关闭硬件自动CRC
	WriteRawRC(RxModeReg, 0x00);
	WriteRawRC(FIFOLevelReg, 0x80);

	WriteRawRC(BitFramingReg, 0x07);
	ucBuf[0] = 0x40;
	status = PcdComMF522(PCD_TRANSCEIVE, ucBuf, 1, ucBuf, &ulLen);

	//DEBUG("safe status  5 %d ulLen %d\n", status, ulLen);

	WriteRawRC(BitFramingReg, 0x00);
	ucBuf[0] = 0x43;
	status = PcdComMF522(PCD_TRANSCEIVE, ucBuf, 1, ucBuf, &ulLen);
	//DEBUG("safe status  6 %d\n", status);

// --- 第四步：发送写指令 0xA0 ---
	ucBuf[0] = 0xA0;
	ucBuf[1] = 0x00; // Block 0
	// 如果你的 PcdComMF522 内部不带软件 CRC 计算，
	CalulateCRC(ucBuf, 2, &ucBuf[2]);
	// 这里需要手动给 0xA0 0x00 计算并追加 2 字节 CRC
	status = PcdComMF522(PCD_TRANSCEIVE, ucBuf, 4, ucBuf, &ulLen);
	//DEBUG("safe status  4 %d\n", status);
	if (status != MI_OK || (ucBuf[0] & 0x0F) != 0x0A) return 0;

	// --- 第五步：写入 16 字节数据 ---
	status = PcdComMF522(PCD_TRANSCEIVE, old_block0, 18, ucBuf, &ulLen);
	//DEBUG("safe status  7 %d\n", status);
	// 环境大扫除
	WriteRawRC(BitFramingReg, 0x00);

	if (status != MI_OK) {
		return 0;
	}

	// --- 第六步：回读验证，确认 UID 真的被改掉了 ---
	// 写命令返回成功不代表一定生效（见 Check_By_Writing_Block0 的同类保护），
	// 这里再读一次 block0，比对写入的 16 字节是否一致，不一致就当没改成功。
	{
		u8 verify[16];
		if (PcdRead(0, verify) != MI_OK) {
			return 0;
		}
		if (memcmp(verify, old_block0, 16) != 0) {
			return 0;
		}
	}
	//DEBUG("New UID Write Success!\n");
	return 1;
}


/*
 * @brief 按块地址与已探测到的卡类型，返回该块应使用的密钥。
 *
 * g_cardKeyMode 由 Check_By_Writing_Block0 认证块 0 时确定：
 *   1 = 老卡：所有扇区均为全 0xFFFFFFFF
 *   2 = 新卡：扇区 0 为 A0A1A2A3A4A5，其余扇区为 D3F7D3F7D3F7
 *   0 = 尚未探测（理论上不会走到，兜底按老卡处理）
 *
 * @param ucAddr 目标块地址，扇区号 = ucAddr / 4
 * @return 该块应使用的 6 字节密钥
 */
u8* GetCardKey(u8 ucAddr) {
	if (g_cardKeyMode == 2) {
		return (ucAddr / 4 == 0) ? Sector0Key : DefaultKey;
	}
	/* 模式 1（老卡）及未探测的兜底情况 */
	return AllFFKey;
}

/*
 * @brief 重建卡片会话（用于认证失败后）。
 *
 * M1 卡在一次认证失败后会进入短暂锁定，此时仅复位 RC522 寄存器不够：
 * 卡片自身仍停留在异常会话中，必须让它退回 IDLE 再重新选卡。
 * 注意不能只发 PcdAnticoll —— 卡片处于 ACTIVE 态时不响应防冲突命令，
 * 必须先 PcdHalt 使其离开 ACTIVE 态，并配合 RF 场复位。
 * 该流程与 CS() 正式读卡前的复位保持一致（已实卡验证可行）。
 *
 * @param pSnr 输入/输出：卡片 4 字节序列号（重新选卡后保持不变）
 * @return MI_OK 会话已重建，可认证；MI_ERR 卡片已离开或无法重新选中
 */
char RebuildCardSession(u8* pSnr) {
	u8 atqa[2];
	u8 localUid[4];

	/* 1. 让卡片退出 ACTIVE 态，否则后续防冲突命令无响应 */
	PcdHalt();
	delay1ms(10);

	/* 2. RF 场复位：天线关→开，强制卡片重置状态机 */
	PcdAntennaOff();
	delay1ms(10);
	PcdAntennaOn();
	delay1ms(10);
	Wdt_Feed();

	/* 3. 重新寻卡 */
	if (PcdRequest(PICC_REQALL, atqa) != MI_OK) {
		return MI_ERR;
	}

	/* 4. 防冲撞取得 UID，并确认仍是同一张卡 */
	if (PcdAnticoll(localUid) != MI_OK) {
		return MI_ERR;
	}
	if (memcmp(pSnr, localUid, 4) != 0) {
		return MI_ERR;
	}

	/* 5. 选卡，进入可认证状态 */
	if (PcdSelect(pSnr) == MI_ERR) {
		return MI_ERR;
	}

	return MI_OK;
}

/**
 * @brief RC522 自恢复：重开天线并重写关键配置寄存器。
 *
 * 现场的静电（ESD）尖峰会通过天线或 SPI 线耦合进 RC522，把配置寄存器打乱：
 *   - TxControlReg 的 Tx1RFEn/Tx2RFEn(0x03) 被清掉 -> 天线完全不发射，永远寻不到卡
 *   - ModeReg / RFCfgReg 被改 -> 通信时序、增益异常，寻卡成功率骤降
 * 这类故障原本必须断电重启才能恢复，这里改为自动检测 + 自动重配。
 *
 * 调用代价：约 30ms（两次 10ms 场复位 + 重配寄存器），只在连续寻卡失败时触发。
 */
void Rc522SelfRecover(void) {
	WriteRawRC(CommandReg, PCD_IDLE);
	ClearBitMask(Status2Reg, 0x08);   /* 关掉 Crypto1 加密位 */
	WriteRawRC(FIFOLevelReg, 0x80);   /* 清空 FIFO */

	PcdAntennaOff();
	delay1ms(10);
	PcdAntennaOn();
	delay1ms(10);
	Wdt_Feed();

	/* 重写模式 / 增益 / 定时器 / 天线使能等关键寄存器 */
	M500PcdConfigISOType('A');
	Wdt_Feed();

	DEBUG("rc522 self-recover done\r\n");
}

/**
 * @brief 探测本卡扇区 0 的密钥方案，设置 g_cardKeyMode。不做任何写操作。
 *
 * 顺序：先试全 0xFFFFFFFF（老卡），失败则重建卡片会话后试 A0 组（新卡）。
 * 认证失败会让 M1 卡进入短暂锁定，仅复位 RC522 寄存器不够，必须先
 * RebuildCardSession() 再试第二套密钥，否则第二次认证也必然失败。
 *
 * 调用前提：卡片已通过 PcdRequest/PcdAnticoll/PcdSelect 处于 ACTIVE 态。
 * 注意：g_cardKeyMode 是全局状态，每张卡都要重新探测，
 *       否则新卡刷完再刷老卡时会对老卡用 D3 密钥而认证失败。
 *
 * @param pUID 已选中卡片的 4 字节 UID
 * @return MI_OK 探测成功并已设置 g_cardKeyMode；MI_ERR 两套密钥都不通
 */
char ProbeSector0Key(u8* pUID) {
	char status;

	status = PcdAuthState(PICC_AUTHENT1A, 0, AllFFKey, pUID);
	if (status == MI_OK) {
		g_cardKeyMode = 1;   /* 老卡：所有扇区都用全 FF */
		DEBUG("key probe: AllFF\n");
		return MI_OK;
	}

	/* 全 FF 失败：卡片已进入锁定状态，必须重建会话再试 A0 组 */
	if (RebuildCardSession(pUID) != MI_OK) {
		/* 卡片已离开或无法重新选中 */
		DEBUG("key probe: rebuild fail\n");
		return MI_ERR;
	}

	status = PcdAuthState(PICC_AUTHENT1A, 0, Sector0Key, pUID);
	if (status == MI_OK) {
		g_cardKeyMode = 2;   /* 新卡：扇区0用A0组，其余用D3组 */
		DEBUG("key probe: A0 series\n");
		return MI_OK;
	}

	/* 两套密钥都不通：必须把模式清零，绝不能残留上一次的探测结果，
	 * 否则下一张卡会先按错误密钥认证一次，白白失败并被误报非法卡。 */
	g_cardKeyMode = 0;
	return MI_ERR;
}

/**
 * @brief 通过尝试修改 Block 0 来检测 CUID / UID(Gen2) 类型复制卡
 *
 * 反误判的三道保险（缺一不可）：
 *   1. 认证失败（密钥未知）时直接返回，不做任何写测试，也不下结论；
 *   2. 写入后必须回读比对：内容真的变了才算"block0 可写"，
 *      排除 NAK 被当成 ACK、或命令超时但 ErrorReg 未置位的情况；
 *   3. 测试值必须真的和原值不同，否则"写成功"可能只是写了相同内容。
 * 无论是否命中，最后都把 block0 恢复成读到的原值。
 *
 * @param pUID: 选卡得到的 4 字节 UID
 * @return 1: 复制卡(Block0可改写), 0: 原厂卡(Block0只读) 或 无法判定
 */
uint8_t Check_By_Writing_Block0(u8* pUID) {
	u8 status;
	u8 block0_data[16];
	u8 test_data[16];
	u8 verify_data[16];
	u8 i;
	u8 writable = 0;

	g_cardWriteProbe = CARD_PROBE_SKIPPED;

	// 1. 认证 0 块 (Sector 0)，同时探测本卡扇区 0 的密钥属于哪一套。
	// 必须先经过 PcdSelect 选中卡片后才能认证。
	status = ProbeSector0Key(pUID);
	if (status != MI_OK) {
		//DEBUG("#check1 %d\n", status);
		// 关键修复：认证失败时，M1卡进入死锁状态+RC522的Crypto1On可能被置位
		// 必须清理RC522状态并做RF场复位，否则后续读卡全部失败
		WriteRawRC(CommandReg, PCD_IDLE);
		ClearBitMask(Status2Reg, 0x08);  // 清除Crypto1On
		WriteRawRC(FIFOLevelReg, 0x80);  // 清空FIFO
		/* 认证都过不去，无法通过写块判断，保持 SKIPPED，绝不能判成原厂卡 */
		return 0;
	}

	// 2. 读取原始 Block 0 数据
	status = PcdRead(0, block0_data);
	if (status != MI_OK) {
		//DEBUG("#check 2 %d\n", status);
		return 0;
	}

	// 3. 构造测试数据：翻转 UID 第一个字节，并同步修正 BCC（第 5 字节）
	memcpy(test_data, block0_data, 16);
	test_data[0] = (u8)(block0_data[0] ^ 0xFF);
	test_data[4] = (u8)(test_data[0] ^ test_data[1] ^ test_data[2] ^ test_data[3]);
	if (memcmp(test_data, block0_data, 16) == 0) {
		/* 测试值与原值相同，写成功也说明不了问题，放弃本次探测 */
		return 0;
	}

	// 4. 尝试写入 Block 0
	status = PcdWrite(0, test_data);

	if (status == MI_OK) {
		/* 5. 回读校验：写命令"成功"但内容没变，说明并不是真的可写。
		 *    原厂卡 block0 的 UID 区由厂商 OTP 固定，写命令理应 NAK；
		 *    若因协议错误/时序问题被误判成 ACK，这一步会拦住。 */
		if (PcdRead(0, verify_data) == MI_OK) {
			writable = 1;
			for (i = 0; i < 16; i++) {
				if (verify_data[i] != test_data[i]) {
					writable = 0;
					break;
				}
			}
		}
	}

	if (writable) {
		// --- 关键：写入并回读一致，说明是复制卡，必须立刻把原始数据还原 ---
		PcdWrite(0, block0_data);
		g_cardWriteProbe = CARD_PROBE_WRITABLE;
		DEBUG("clone: block0 writable\n");
	} else {
		/* 认证成功但 block0 写不进去 —— 原厂卡（OTP 写保护）的特征。
		 * 这里只当作"暂未发现可写"，不作为定案依据，仍允许后门探测继续。 */
		g_cardWriteProbe = CARD_PROBE_READONLY;
	}

	return writable;
}




/*
 * 函数名：PcdRequest
 * 描述  ：寻卡
 * 输入  ：ucReq_code，寻卡方式
 *                     = 0x52，寻感应区内所有符合14443A标准的卡
 *                     = 0x26，寻未进入休眠状态的卡
 *         pTagType，卡片类型代码
 *                   = 0x4400，Mifare_UltraLight
 *                   = 0x0400，Mifare_One(S50)
 *                   = 0x0200，Mifare_One(S70)
 *                   = 0x0800，Mifare_Pro(X))
 *                   = 0x4403，Mifare_DESFire
 * 返回  : 状态值
 *         = MI_OK，成功
 * 调用  ：外部调用
 */
char PcdRequest(u8 ucReq_code, u8* pTagType) {
	char cStatus;
	u8 ucComMF522Buf[MAXRLEN];
	u32 ulLen;


	ClearBitMask(Status2Reg, 0x08);	//清理指示MIFARECyptol单元接通以及所有卡的数据通信被加密的情况
	WriteRawRC(BitFramingReg, 0x07);	//	发送的最后一个字节的 七位
	SetBitMask(TxControlReg, 0x03);	//TX1,TX2管脚的输出信号传递经发送调制的13.56的能量载波信号

	ucComMF522Buf[0] = ucReq_code;		//存入 卡片命令字

	cStatus = PcdComMF522(PCD_TRANSCEIVE, ucComMF522Buf, 1, ucComMF522Buf, &ulLen);	//寻卡  

	if ((cStatus == MI_OK) && (ulLen == 0x10))	//寻卡成功返回卡类型 
	{
		*pTagType = ucComMF522Buf[0];
		*(pTagType + 1) = ucComMF522Buf[1];
	}

	else
		cStatus = MI_ERR;


	return cStatus;


}


/*
 * 函数名：PcdAnticoll
 * 描述  ：防冲撞
 * 输入  ：pSnr，卡片序列号，4字节
 * 返回  : 状态值
 *         = MI_OK，成功
 * 调用  ：外部调用
 */
char PcdAnticoll(u8* pSnr) {
	char cStatus;
	u8 uc, ucSnr_check = 0;
	u8 ucComMF522Buf[MAXRLEN];
	u32 ulLen;


	ClearBitMask(Status2Reg, 0x08);		//清MFCryptol On位 只有成功执行MFAuthent命令后，该位才能置位
	WriteRawRC(BitFramingReg, 0x00);		//清理寄存器 停止收发
	ClearBitMask(CollReg, 0x80);			//清ValuesAfterColl所有接收的位在冲突后被清除

	ucComMF522Buf[0] = 0x93;	//卡片防冲突命令
	ucComMF522Buf[1] = 0x20;

	cStatus = PcdComMF522(PCD_TRANSCEIVE, ucComMF522Buf, 2, ucComMF522Buf, &ulLen);//与卡片通信

	if (cStatus == MI_OK)		//通信成功
	{
		for (uc = 0; uc < 4; uc++) {
			*(pSnr + uc) = ucComMF522Buf[uc];			//读出UID
			ucSnr_check ^= ucComMF522Buf[uc];
		}

		if (ucSnr_check != ucComMF522Buf[uc])
			cStatus = MI_ERR;

	}

	SetBitMask(CollReg, 0x80);


	return cStatus;


}


/*
 * 函数名：CalulateCRC
 * 描述  ：用RC522计算CRC16
 * 输入  ：pIndata，计算CRC16的数组
 *         ucLen，计算CRC16的数组字节长度
 *         pOutData，存放计算结果存放的首地址
 * 返回  : 无
 * 调用  ：内部调用
 */
void CalulateCRC(u8* pIndata, u8 ucLen, u8* pOutData) {
	u8 uc, ucN;


	ClearBitMask(DivIrqReg, 0x04);

	WriteRawRC(CommandReg, PCD_IDLE);

	SetBitMask(FIFOLevelReg, 0x80);

	for (uc = 0; uc < ucLen; uc++)
		WriteRawRC(FIFODataReg, *(pIndata + uc));

	WriteRawRC(CommandReg, PCD_CALCCRC);

	uc = 0xFF;

	do {
		ucN = ReadRawRC(DivIrqReg);
		uc--;
	} while ((uc != 0) && !(ucN & 0x04));

	pOutData[0] = ReadRawRC(CRCResultRegL);
	pOutData[1] = ReadRawRC(CRCResultRegM);


}


/*
 * 函数名：PcdSelect
 * 描述  ：选定卡片
 * 输入  ：pSnr，卡片序列号，4字节
 * 返回  : 状态值
 *         = MI_OK，成功
 * 调用  ：外部调用
 */
char PcdSelect(u8* pSnr) {
	char ucN;
	u8 uc;
	u8 ucComMF522Buf[MAXRLEN];
	u32  ulLen = 0;


	ucComMF522Buf[0] = PICC_ANTICOLL1;
	ucComMF522Buf[1] = 0x70;
	ucComMF522Buf[6] = 0;

	for (uc = 0; uc < 4; uc++) {
		ucComMF522Buf[uc + 2] = *(pSnr + uc);
		ucComMF522Buf[6] ^= *(pSnr + uc);
	}

	CalulateCRC(ucComMF522Buf, 7, &ucComMF522Buf[7]);

	ClearBitMask(Status2Reg, 0x08);



	ucN = PcdComMF522(PCD_TRANSCEIVE, ucComMF522Buf, 9, ucComMF522Buf, &ulLen);

	// DEBUG("ulLen%d\n", ulLen);
	if ((ucN == MI_OK) && (ulLen == 0x18))
		ucN = ucComMF522Buf[0];
	else
		ucN = MI_ERR;


	return ucN;


}


/*
 * 函数名：PcdAuthState
 * 描述  ：验证卡片密码
 * 输入  ：ucAuth_mode，密码验证模式
 *                     = 0x60，验证A密钥
 *                     = 0x61，验证B密钥
 *         u8 ucAddr，块地址
 *         pKey，密码
 *         pSnr，卡片序列号，4字节
 * 返回  : 状态值
 *         = MI_OK，成功
 * 调用  ：外部调用
 */
char PcdAuthState(u8 ucAuth_mode, u8 ucAddr, u8* pKey, u8* pSnr) {
	char cStatus;
	u8 uc, ucComMF522Buf[MAXRLEN];
	u32 ulLen;


	ucComMF522Buf[0] = ucAuth_mode;
	ucComMF522Buf[1] = ucAddr;

	for (uc = 0; uc < 6; uc++)
		ucComMF522Buf[uc + 2] = *(pKey + uc);

	for (uc = 0; uc < 4; uc++)
		ucComMF522Buf[uc + 8] = *(pSnr + uc);

	cStatus = PcdComMF522(PCD_AUTHENT, ucComMF522Buf, 12, ucComMF522Buf, &ulLen);



	u8 temp = ReadRawRC(Status2Reg);

	DEBUG("Auth state %02x status2reg %02x\n", cStatus, temp);

	if ((cStatus != MI_OK) || (!(temp & 0x08)))
		cStatus = MI_ERR;


	return cStatus;


}


/*
 * 函数名：PcdWrite
 * 描述  ：写数据到M1卡一块
 * 输入  ：u8 ucAddr，块地址
 *         pData，写入的数据，16字节
 * 返回  : 状态值
 *         = MI_OK，成功
 * 调用  ：外部调用
 */
char PcdWrite(u8 ucAddr, u8* pData) {
	char cStatus;
	u8 uc, ucComMF522Buf[MAXRLEN];
	u32 ulLen;


	ucComMF522Buf[0] = PICC_WRITE;
	ucComMF522Buf[1] = ucAddr;

	CalulateCRC(ucComMF522Buf, 2, &ucComMF522Buf[2]);

	cStatus = PcdComMF522(PCD_TRANSCEIVE, ucComMF522Buf, 4, ucComMF522Buf, &ulLen);

	/* DEBUG("cStatus0 ...") 已注释：会经软件串口关中断发送 */

	if ((cStatus != MI_OK) || (ulLen != 4) || ((ucComMF522Buf[0] & 0x0F) != 0x0A))
		cStatus = MI_ERR;

	/* DEBUG("cStatus1 ...") 已注释：同上 */
	if (cStatus == MI_OK) {
		//memcpy(ucComMF522Buf, pData, 16);
		for (uc = 0; uc < 16; uc++)
			ucComMF522Buf[uc] = *(pData + uc);

		CalulateCRC(ucComMF522Buf, 16, &ucComMF522Buf[16]);

		cStatus = PcdComMF522(PCD_TRANSCEIVE, ucComMF522Buf, 18, ucComMF522Buf, &ulLen);
		/* DEBUG("cStatus2 ...") 已注释：同上 */
		if ((cStatus != MI_OK) || (ulLen != 4) || ((ucComMF522Buf[0] & 0x0F) != 0x0A))
			cStatus = MI_ERR;

	}


	return cStatus;


}


/*
 * 函数名：PcdRead
 * 描述  ：读取M1卡一块数据
 * 输入  ：u8 ucAddr，块地址
 *         pData，读出的数据，16字节
 * 返回  : 状态值
 *         = MI_OK，成功
 * 调用  ：外部调用
 */
char PcdRead(u8 ucAddr, u8* pData) {
	char cStatus;
	u8 uc, ucComMF522Buf[MAXRLEN];
	u32 ulLen;
	ucComMF522Buf[0] = PICC_READ;
	ucComMF522Buf[1] = ucAddr;
	CalulateCRC(ucComMF522Buf, 2, &ucComMF522Buf[2]);
	cStatus = PcdComMF522(PCD_TRANSCEIVE, ucComMF522Buf, 4, ucComMF522Buf, &ulLen);
	if ((cStatus == MI_OK) && (ulLen == 0x90)) {
		for (uc = 0; uc < 16; uc++)
			*(pData + uc) = ucComMF522Buf[uc];
	} else
		cStatus = MI_ERR;
	return cStatus;
}


/*
 * 函数名：PcdHalt
 * 描述  ：命令卡片进入休眠状态
 * 输入  ：无
 * 返回  : 状态值
 *         = MI_OK，成功
 * 调用  ：外部调用
 */
char PcdHalt(void) {
	u8 ucComMF522Buf[MAXRLEN];
	u32  ulLen;


	ucComMF522Buf[0] = PICC_HALT;
	ucComMF522Buf[1] = 0;

	CalulateCRC(ucComMF522Buf, 2, &ucComMF522Buf[2]);
	PcdComMF522(PCD_TRANSCEIVE, ucComMF522Buf, 4, ucComMF522Buf, &ulLen);

	return MI_OK;

}


/*
 * 函数名：DealWithNewGunma
 * 描述  ：正式处理新滚码
 * 输入  ：新滚码
 * 返回  : 状态值
 *         = MI_OK，成功
 * 调用  ：外部调用
 */

void DealWithNewGunma(u8 newGunma, u8 oldGunma) {

	IC_NODE_TYPE* pNode = (IC_NODE_TYPE*)&gIcSectorBuf;
	int i;
	uint8_t addr = gGunmaSetting.sector_no * 4; // 所在扇区的地址

	uint8_t blockIndex = 0;
	uint8_t needWriteAllBlocks = 0;   /* 扇区满淘汰时，block0/1/2 内容均变化，需整段写回 */
	uint8_t sectorBase = 0;            /* 滚码扇区基址（块地址），淘汰时用于整段写回 */
	uint8_t bi = 0;                    /* 整段写回时的 block 循环变量 */
	char result;
	u8   buf[32] = { 0 };
	u8 verify_data[16] = { 0 }; // 用于写后校验

	if (addr == 0) {
		buf[0] = GUNMA_IC_VERIFY_RESULT_FAIL_SYSTEM_ERROR;
		buf[1] = newGunma;
		gunmaProtocol_Send(GUNMA_CMD_IC_VERIFY_RESULT, buf, 3);
		delay1ms(1000);
		return;
	}
	if (oldGunma == 0) {
		// 没有旧滚码：按gunma_device_id查找，写入新滚码，gunma_old置0
		for (i = 0; i < 12; i++, pNode++) {
			if (pNode->gunma_device_id == gGunmaSetting.gunmaDeviceId || pNode->gunma_device_id == 0) {
				if (pNode->gunma_device_id == 0) {
					pNode->gunma_device_id = gGunmaSetting.gunmaDeviceId;
				}
				pNode->gunma = newGunma;
				pNode->gunma_old = oldGunma;  // =0
				DEBUG("i %d gunma %d, gunma_old %d, gunmadeviceid %d", i, newGunma, oldGunma, pNode->gunma_device_id);
				break;
			}
		}
	} else {
		// 双滚码方案：在IC卡中查找旧滚码(匹配gunma或gunma_old任一即可)
		for (i = 0; i < 12; i++, pNode++) {
			if (pNode->gunma == oldGunma || pNode->gunma_old == oldGunma) {
				pNode->gunma_device_id = gGunmaSetting.gunmaDeviceId;
				// 双滚码轮转: 新滚码→gunma, 当前匹配的旧滚码→gunma_old
				pNode->gunma = newGunma;
				pNode->gunma_old = oldGunma;
				DEBUG("Dual gunma write: new=%d old=%d at idx=%d", newGunma, oldGunma, i);
				break;
			}
		}
	}

	if (i >= 12) {
		/* 12 个节点（block0~2）全部占满。
		 *
		 * oldGunma != 0：说明卡上的滚码与设备侧已知的都不匹配，
		 *                这是复制卡的判据，直接上报复制卡，不做淘汰。
		 *
		 * oldGunma == 0：属于新卡首次登记，空间不足时淘汰最旧的一个 block：
		 *                block0 丢弃，block1 -> block0，block2 -> block1，
		 *                腾出的 block2 用于写入本次新滚码。
		 *                注意可操作的只有 block0~2，block3 不参与读写。
		 */
		if (oldGunma != 0) {
			buf[0] = GUNMA_IC_VERIFY_RESULT_FAIL_FUZHI_CARD;
			buf[1] = newGunma;
			gunmaProtocol_Send(GUNMA_CMD_IC_VERIFY_RESULT, buf, 3);
			return;
		}

		/* 淘汰最旧 block：block0 丢弃，后两块整体前移一位 */
		memmove(&gIcSectorBuf.block[0], &gIcSectorBuf.block[1],
			2 * sizeof(IC_BLOCK_TYPE));
		/* 腾出的 block2 先清零，再写入本次新数据（新数据落在 block2 首节点） */
		memset(&gIcSectorBuf.block[2], 0, sizeof(IC_BLOCK_TYPE));
		pNode = (IC_NODE_TYPE*)&gIcSectorBuf.block[2];
		pNode->gunma_device_id = gGunmaSetting.gunmaDeviceId;
		pNode->gunma           = newGunma;
		pNode->gunma_old       = oldGunma;   /* 此时为 0 */
		DEBUG("sector full: drop block0, shift, write block2 devid=%d gunma=%d",
			gGunmaSetting.gunmaDeviceId, newGunma);

		/* 指向腾出的 block2：blockIndex = i/4 = 2 */
		i = 8;                    /* 使 blockIndex = 8/4 = 2，即腾出的 block2 */
		needWriteAllBlocks = 1;   /* 前移影响了 block0/1，需整段写回 */
	}

	blockIndex = i / 4; // 计算需要写入数据的块地址偏移
	addr = addr + blockIndex; // 计算所在块在的地址

	DEBUG("DealWithNewGunma %d %d %d", addr, blockIndex, newGunma);

	// 在 DealWithNewGunma 内部调用写操作前
	PcdHalt(); // 先停掉之前的乱七八糟的状态
	WriteRawRC(CommandReg, PCD_IDLE);
	ClearBitMask(Status2Reg, 0x08); // 彻底关掉上一次 DealWithCard 留下的加密位
	WriteRawRC(FIFOLevelReg, 0x80); // 清空 FIFO

	// --- 第一步：物理唤醒 (针对 Stat1 0x31) ---

		  /*
		PcdAntennaOff();
		delay1ms(50);
		PcdAntennaOn();
		delay1ms(50);
		Wdt_Feed();
			*/
			// --- 第二步：清理寄存器 ---
#if 0	
	WriteRawRC(CommandReg, PCD_IDLE);
	ClearBitMask(Status2Reg, 0x08);
	WriteRawRC(BitFramingReg, 0x07); // 寻卡模式				
	DEBUG("pchalt 2");
	Wdt_Feed();
	if (PcdRequest(PICC_REQALL, g_ucTempbuf) == MI_OK) {
		DEBUG("pchalt 3");
		if (PcdAnticoll(active_uid) == MI_OK) {
			DEBUG("pchalt 4");
			if (PcdSelect(active_uid) != MI_ERR) {
				DEBUG("pchalt 5");
				// 重新认证目标地址
				if (PcdAuthState(PICC_AUTHENT1A, addr, GetCardKey(addr), active_uid) == MI_OK) {
					// 此时再调用 PcdWrite
					Wdt_Feed();
					result = PcdWrite(addr, (u8*)(&gIcSectorBuf.block[blockIndex]));
					DEBUG("PcdWrite resut %d addr %d blockIndex %d\n ", result, addr, blockIndex);

					if (result == MI_OK) {
						buf[0] = GUNMA_IC_VERIFY_RESULT_SUCCESS;
						buf[1] = newGunma;
						gunmaProtocol_Send(GUNMA_CMD_IC_VERIFY_RESULT, buf, 3);
					}
				}
			}
		}
	} else {
		u8 err = ReadRawRC(ErrorReg);
		u8 st1 = ReadRawRC(Status1Reg);
		DEBUG("Request Fail! Err:0x%02X, Stat1:0x%02X\n", err, st1);
	}
#else
		// 改进后的逻辑：增加内部重试和强制复位
	/* 原来是 15 轮，最坏约 900ms，逼近看门狗 820ms 的余量；5 轮已远超实际需要 */
	int auth_retry = 5;
	while (auth_retry--) {
		Wdt_Feed();
		//WriteRawRC(CommandReg, PCD_IDLE);
		//ClearBitMask(Status2Reg, 0x08); // 关键：每一轮认证前都必须关掉加密位

		if (PcdRequest(PICC_REQALL, g_ucTempbuf) == MI_OK) {
			if (PcdAnticoll(active_uid) == MI_OK) {
				if (PcdSelect(active_uid) != MI_ERR) {
					if (PcdAuthState(PICC_AUTHENT1A, addr, GetCardKey(addr), active_uid) == MI_OK) {
						// 授权成功，执行写入（带内部重试）
						int write_retry = 3;
						int write_ok_but_mismatch = 0;
						while (write_retry--) {
							Wdt_Feed();
							/* 写入本 block；若刚发生扇区满淘汰，则 block0~2 内容均已变化，
							 * 需要把整段（3 个 block）写回，否则卡片上的顺序与内存不一致。 */
							if (needWriteAllBlocks) {
								sectorBase = addr - blockIndex;   /* 还原扇区基址（块地址） */
								result = MI_OK;
								for (bi = 0; bi < 3; bi++) {
									result = PcdWrite(sectorBase + bi,
										(u8*)(&gIcSectorBuf.block[bi]));
									Wdt_Feed();
									if (result != MI_OK) {
										DEBUG("shift write fail blk=%d", bi);
										break;
									}
								}
							} else {
								result = PcdWrite(addr, (u8*)(&gIcSectorBuf.block[blockIndex]));
							}

							if (result == MI_OK) {
								// --- 原子性校验：写完立刻读回来比对 ---
								delay1ms(5);
								if (PcdRead(addr, verify_data) == MI_OK) {
									if (memcmp(verify_data, &gIcSectorBuf.block[blockIndex], 16) == 0) {
										// 物理写入完全确认，发送成功协议
										buf[0] = GUNMA_IC_VERIFY_RESULT_SUCCESS;
										buf[1] = newGunma;
										memcpy(buf + 2, active_uid, 4);
										gunmaProtocol_Send(GUNMA_CMD_IC_VERIFY_RESULT, buf, 7);
										DEBUG("Gunma Write & Verify Success! Addr:%d\n", addr);

										PcdHalt();
										// 成功刷卡之后稍作停顿，防止同一张卡被立即重复处理。
										// 防抖主要由 CS() 的 tick 门限负责，这里只需等卡片离开感应区。
										delay1ms(80);
										Wdt_Feed();
										delay1ms(80);
										Wdt_Feed();
										return; // 成功后直接跳出函数
									}
									// 写入成功但数据不一致，标记并继续重试
									write_ok_but_mismatch = 1;
									DEBUG("Write OK but mismatch, retry:%d\n", write_retry);
								} else {
									write_ok_but_mismatch = 2;
								}
								break;
							}
						}

						// 写重试耗尽：如果写入成功过但数据始终不一致，读卡内实际滚码作为结果
						if (write_ok_but_mismatch) {
							IC_NODE_TYPE* pActualNode = (IC_NODE_TYPE*)verify_data;
							uint8_t actualGunma = 0;
							buf[0] = GUNMA_IC_VERIFY_RESULT_SUCCESS;
							buf[1] = actualGunma;
							memcpy(buf + 2, active_uid, 4);
							gunmaProtocol_Send(GUNMA_CMD_IC_VERIFY_RESULT, buf, 7);
							DEBUG("Gunma Write Mismatch, Use Card Gunma:%d (expected:%d)\n", actualGunma, newGunma);
							PcdHalt();
							return;

						}
						Wdt_Feed();
					}
				}
			}
		}
		// 如果失败，强制关一下天线再开（场复位），给卡片喘息机会
		PcdAntennaOff();
		delay1ms(10);
		PcdAntennaOn();
		delay1ms(10);
	}
	// 4. 彻底失败处理
	u8 err = ReadRawRC(ErrorReg);
	u8 st1 = ReadRawRC(Status1Reg);
	DEBUG("Write Final Fail! Err:0x%02X, Stat1:0x%02X\n", err, st1);

	buf[0] = GUNMA_IC_VERIFY_RESULT_FAIL_GUNMA_WRITE_FAIL;
	buf[1] = newGunma;
	gunmaProtocol_Send(GUNMA_CMD_IC_VERIFY_RESULT, buf, 3);

#endif


}

/*
 * 函数名：DealWithCard
 * 描述  ：正式处理卡
 * 输入  ：卡号
 * 返回  : 状态值
 *         = MI_OK，成功
 * 调用  ：外部调用
 */
/* 记录「该卡已向主板上报」，使同一张卡在场时被静默。
 * 成功与失败都需调用：同一张卡在流程中可能交替产生两种结果。
 * 同时重置「连续读不到」计数并记录封顶起点。 */
static void CardMarkReported(const u8* UID) {
	if (UID == NULL) {
		return;
	}
	/* 新卡或本卡首次进入去重：重置封顶计时；同卡重复上报不再刷新，
	 * 否则封顶时间会被无限延后而失效。 */
	if (!g_lastSeenValid || memcmp(g_lastSeenUID, (const void*)UID, 4) != 0) {
		g_suppressStartTick = Get_SysTick();
	}
	memcpy(g_lastSeenUID, UID, 4);
	g_lastSeenValid   = 1;
	g_goneFailCnt     = 0;
}

char DealWithCard(u8* UID) {
	u8 result = 0;
	u8 addr = gGunmaSetting.sector_no == 0 ? 8 : gGunmaSetting.sector_no * 4;
	IC_NODE_TYPE* icNode;

	u8 gunma = 0;
	u8 buf[16] = { 0 };
	u32 activeId = 0;
	int i;


	if (gGunmaSetting.gunmaDeviceId == 0) {
		memcpy(buf, UID, 4);
		memcpy(buf + 4, &gunma, 1);
		gunmaProtocol_Send(GUNMA_CMD_RECEIVE_CARDNO, buf, 6);
		CardMarkReported(UID);
		gGunamICState = GUNMA_IC_STATE_IDLE;
		return MI_OK;
	}

	if (addr == 0) {
		return MI_ERR;
	}

	gGunamICState = GUNMA_IC_STATE_SENDING_IC_CARD;
	DEBUG("%02x %02x %02x %02x %d\n", UID[0], UID[1], UID[2], UID[3], addr);

	result = PcdAuthState(PICC_AUTHENT1A, addr, GetCardKey(addr), UID);
	Wdt_Feed();

	if (result != MI_OK) {
		/* 认证失败：卡密钥非默认 0xFFFFFFFF（或密钥 A 不可用）。
		 * 原先直接 return，不向 HC32 上报，表现为刷卡完全无反应；
		 * 现上报非法卡事件，使主机端能给出报警提示。 */
		DEBUG("auth fail");
		buf[0] = GUNMA_IC_VERIFY_RESULT_FAIL_INVALID_CARD;
		buf[1] = INVALID_CARD_AUTH_FAIL;
		gunmaProtocol_Send(GUNMA_CMD_IC_VERIFY_RESULT, buf, 2);
		CardMarkReported(UID);
		return MI_ERR;
	}

	memset(&gIcSectorBuf, 0, sizeof(gIcSectorBuf));
	for (i = 0; i < 3; i++) {
		int j = 0;
		do {
			result = PcdRead(addr + i, (u8*)(gIcSectorBuf.block + i));
			j++;
			if (j > 3) {
				buf[0] = GUNMA_IC_VERIFY_RESULT_FAIL_GUNMA_WRITE_FAIL;
				buf[1] = INVALID_CARD_7_UID;
				gunmaProtocol_Send(GUNMA_CMD_IC_VERIFY_RESULT, buf, 2);
				CardMarkReported(UID);
				return MI_ERR;
			}
		} while (result != MI_OK);
		Wdt_Feed();
	}

	IC_NODE_TYPE* pNode = (IC_NODE_TYPE*)&gIcSectorBuf;


	for (i = 0; i < 12; i++, pNode++) {
		if (pNode->gunma_device_id == gGunmaSetting.gunmaDeviceId) {
			break;
		}
	}

	if (i < 12) {
		// 双滚码方案：发送2字节滚码 [gunma, gunma_old]
		u8 gunma_buf[2];
		gunma_buf[0] = pNode->gunma;
		gunma_buf[1] = pNode->gunma_old;
		memcpy(buf, UID, 4);
		memcpy(buf + 4, gunma_buf, 2);
		gunmaProtocol_Send(GUNMA_CMD_RECEIVE_CARDNO, buf, 6);
		CardMarkReported(UID);
	} else {
		memcpy(buf, UID, 4);
		memset(buf + 4, 0, 2);
		gunmaProtocol_Send(GUNMA_CMD_RECEIVE_CARDNO, buf, 6);
		CardMarkReported(UID);
	}
	gGunamICState = GUNMA_IC_STATE_SENDING_IC_CARD;
	return MI_OK;

}


void IC_CMT(u8* UID, u8* KEY, u8 RW, u8* Dat) {
	u8 ucArray_ID[4] = { 0 };//先后存放IC卡的类型和UID(IC卡序列号)
	PcdRequest(0x52, ucArray_ID);//寻卡
	PcdAnticoll(ucArray_ID);//防冲撞
	PcdSelect(UID);//选定卡
	PcdAuthState(0x60, 0x10, KEY, UID);//校验
	if (RW)//读写选择，1是读，0是写
		PcdRead(0, Dat);
	else
		PcdWrite(0x10, Dat);
	PcdHalt();
}


void CS(void) {
	char status;
	uint8_t buf[64];
	uint32_t current_tick;
	int result;
	/* 抗静电自恢复：曾经成功读过卡之后，如果连续寻卡失败到阈值，
	 * 说明 RC522 的配置寄存器很可能被 ESD 打乱（天线使能位被清等），
	 * 自动重开天线并重写配置，避免"必须断电重启才恢复"。 */
	static uint8_t  s_scanFail   = 0;
	static uint8_t  s_everScanned = 0;
#define RC522_SCAN_FAIL_RECOVER_TH  80   /* 80 次 × 约 10ms ≈ 0.8s 无卡 */

	// 1. 暴力复位环境

	status = PcdRequest(PICC_REQALL, g_ucTempbuf);

	if (status == MI_OK) {
		s_scanFail = 0;
		s_everScanned = 1;
		g_goneFailCnt = 0;   /* 读到卡：清零连续失败计数 */
	} else {
		/* 读不到卡：单次失败非常常见（卡片 ACTIVE 态、天线临界位置等），
		 * 不能视为卡已离开。只有连续 CARD_GONE_FAIL_CNT 次读不到，
		 * 才判定卡片已离开并释放去重状态，使再次靠近时立即重新处理。 */
		if (g_lastSeenValid && ++g_goneFailCnt >= CARD_GONE_FAIL_CNT) {
			g_lastSeenValid = 0;
			g_goneFailCnt   = 0;
			DEBUG("card gone, release");
		}
		if (s_everScanned && (++s_scanFail >= RC522_SCAN_FAIL_RECOVER_TH)) {
			s_scanFail = 0;
			DEBUG("rc522 scan fail x%d, self recover\r\n", RC522_SCAN_FAIL_RECOVER_TH);
			Rc522SelfRecover();
		}
	}

	if (status == MI_OK) {
		// ATQA的值为0x44，7位id，直接返回
		if ((g_ucTempbuf[1] & 0x40) != 0) {
			if (!(RC522_GUNMA_MODE && RC522_GUNMA_SKIP_CLONE)) {
				buf[0] = GUNMA_IC_VERIFY_RESULT_FAIL_INVALID_CARD;
				buf[1] = INVALID_CARD_7_UID;
				gunmaProtocol_Send(GUNMA_CMD_IC_VERIFY_RESULT, buf, 2);
				return;
			}
			/* 滚码模式：7 位 UID 卡不拦截，直接往下走，由滚码流程决定结果 */
		}
		u8* SelectedSnr = g_ucTempbuf + 2;

		if (PcdAnticoll(SelectedSnr) == MI_OK) {

			status = PcdSelect(SelectedSnr);
			result = memcmp(active_uid, SelectedSnr, 4);
			current_tick = Get_SysTick();
			// 处理溢出的情况
			if (current_tick < wait_start_tick) {
				wait_start_tick = current_tick;
			}
			if (status == SAK_CPU_NFC) {
				/* 滚码模式可跳过 CPU 卡拦截；否则 CPU 卡根本不支持 M1 密钥认证，
				 * 放行也只会一路失败到滚码写入，反而更慢。 */
				if (RC522_GUNMA_MODE && RC522_GUNMA_SKIP_CLONE) {
					/* 跳过，继续走滚码流程 */
				} else {
					// 仅仅在不是同一个卡号，或者刷卡时间大于2秒，进行播报，否则仅仅返回
					if (result != 0 || (current_tick - wait_start_tick) > 2000) {
						memcpy(active_uid, SelectedSnr, 4);

						wait_start_tick = current_tick;
						buf[0] = GUNMA_IC_VERIFY_RESULT_FAIL_INVALID_CARD;
						buf[1] = INVALID_CARD_NFC_CPU;
						gunmaProtocol_Send(GUNMA_CMD_IC_VERIFY_RESULT, buf, 2);
						CardMarkReported(SelectedSnr); /* 同卡去重 */
						PcdHalt();
					}
					return;
				}
			}

			// 做卡的重复检测
			/*
			if((result == 0 || result == -1) && (current_tick - wait_start_tick) < 4000){
				PcdHalt();
				return;
			} */
			// 禁止卡刷太快（1 tick ≈ 1.167ms：PCLK 24MHz / BtPCLKDiv8 / 3500）
			// 400 tick ≈ 467ms：同一张卡在此窗口内的重复刷卡直接忽略
			DEBUG("%d, %d\n", current_tick - wait_start_tick, gGunamICState);
			if (current_tick - wait_start_tick < 400) {
				return;
			}
			// 1200 tick ≈ 1.4s：状态尚未回到 IDLE 时也不重复处理
			if ((current_tick - wait_start_tick) < 1200 && gGunamICState != GUNMA_IC_STATE_IDLE) {

				PcdHalt();
				Wdt_Feed();

				return;
			}
			/* 同卡去重：这张卡已上报过、且尚未判定离开射频场，
			 * 直接放弃本次处理，使卡放在读头上只播报一次。
			 * 封顶保护：若去重持续超过 CARD_SUPPRESS_MAX_TICK（卡片一直
			 * 不稳定地被读到，凑不满连续失败次数），强制释放一次，
			 * 保证任何情况下都能重新刷卡，不会永久卡死。 */
			if (g_lastSeenValid && memcmp(g_lastSeenUID, SelectedSnr, 4) == 0) {
				if ((uint32_t)(current_tick - g_suppressStartTick) < CARD_SUPPRESS_MAX_TICK) {
					DEBUG("dup card suppressed");
					PcdHalt();
					Wdt_Feed();
					return;
				}
				/* 超过封顶时间：释放去重，按新卡处理 */
				DEBUG("suppress timeout, release");
				g_lastSeenValid = 0;
				g_goneFailCnt   = 0;
			}
			gGunamICState = GUNMA_IC_STATE_SELECT_CARD;  // 进入选卡阶段
			memcpy(active_uid, SelectedSnr, 4);
			wait_start_tick = current_tick;
			DEBUG("1:%d, %d\n", current_tick - wait_start_tick, gGunamICState);
			// DEBUG("%02X %02X %02X %02X", SelectedSnr[0],SelectedSnr[1],SelectedSnr[2],SelectedSnr[3]);

			/* 滚码模式（已配置滚码设备号 gGunmaSetting.gunmaDeviceId != 0）下只做滚码验证，
			 * 跳过全部克隆检测：滚码是最高优先级业务，复制卡判定结果本来也不参与滚码流程，
			 * 而克隆检测每张卡要花 40~140ms（block0 写测试 + 0x40/0x43 超时探测 + 会话重建）。
			 * 滚码失败由 DealWithNewGunma 自己上报，这里不再补跑任何检测。
			 * 开关见 rc522_function.h 的 RC522_GUNMA_MODE。 */
			if (RC522_GUNMA_MODE && gGunmaSetting.gunmaDeviceId != 0) {

				/* 跳过克隆检测，但仍必须探测本卡扇区 0 的密钥方案：
				 * GetCardKey() 依赖 g_cardKeyMode，未探测时会一律用全 FF 认证，
				 * 改过密码的新卡（A0/D3 系列）必然认证失败并被上报非法卡。
				 * 这里只做认证试探，不写任何块，老卡 1~2ms，新卡多一次会话重建约 30ms。 */
				DEBUG("gunma mode: skip clone check\r\n");
				ProbeSector0Key(SelectedSnr);
			} else {

			uint8_t isClone = 0;

			if (Check_By_Writing_Block0(SelectedSnr)) {

				gGunamICState = GUNMA_IC_STATE_IDLE;
				isClone = 1;
				DEBUG("Detected: CUID Card (Writability)\r\n");
			} else if (g_cardWriteProbe != CARD_PROBE_SKIPPED && Check_Is_CloneCard(SelectedSnr)) {

				/* 只有 block0 认证通过、并且写测试确认不可写（原厂卡特征）时才做后门探测：
				 * 认证都过不去说明密钥未知，此时不能靠一个容易误判的探测就给卡改 UID。 */
				if (Safe_Write_UID_Backdoor()) {
					isClone = 2;
					DEBUG("Detected: UID/Magic Card (Backdoor)\r\n");
				}
			}

			if (isClone == 1) {
				/* 复制卡：block0 可改写 */
				buf[0] = GUNMA_IC_VERIFY_RESULT_FAIL_FUZHI_CARD;
				buf[1] = INVALID_CARD_WRITE_0_SECTOR;
				gunmaProtocol_Send(GUNMA_CMD_IC_VERIFY_RESULT, buf, 2);
				CardMarkReported(SelectedSnr); /* 同卡去重：该卡已上报，刷新静默窗口 */
				PcdHalt();
				delay1ms(10); // 等待处理完成再处理下一个指令
				return;
			}

			if (isClone == 2) {
				/* 后门卡：0x40/0x43 有正确响应，且 UID 改动确实生效 */
				buf[0] = GUNMA_IC_VERIFY_RESULT_FAIL_FUZHI_CARD;
				buf[1] = INVALID_CARD_BACK_DOOR;
				gunmaProtocol_Send(GUNMA_CMD_IC_VERIFY_RESULT, buf, 2);
				CardMarkReported(SelectedSnr); /* 同卡去重：该卡已上报，刷新静默窗口 */
				PcdHalt();
				delay1ms(10);
				return;
			}

			} /* end of non-gunma-mode clone check */

			// --- 第二阶段：准备正式读卡 (关键修复点) ---
			// 只有做过克隆检测时才需要这套 RF 复位：Check_By_Writing_Block0 认证失败后
			// M1 卡会进入死锁状态，仅靠 PcdHalt 无法恢复，必须天线关→开。
			// 滚码模式下完全没做克隆检测，卡片状态干净，这 31ms 白花，直接跳过。
			if (!(RC522_GUNMA_MODE && gGunmaSetting.gunmaDeviceId != 0)) {
				PcdHalt();
				delay1ms(10);
				// RF场复位：模拟卡片离开再靠近，强制卡片重置状态机
				PcdAntennaOff();
				delay1ms(10);
				PcdAntennaOn();
				delay1ms(10);
				Wdt_Feed();
			}

			Wdt_Feed();
			int auth_retry = 5;
			while (auth_retry--) {
				WriteRawRC(CommandReg, PCD_IDLE);
				ClearBitMask(Status2Reg, 0x08); // 关键：每一轮认证前都必须关掉加密位
				status = PcdRequest(PICC_REQALL, g_ucTempbuf);
				if (status == MI_OK) {
					if (PcdAnticoll(SelectedSnr) == MI_OK) {
						if (PcdSelect(SelectedSnr) != MI_ERR) {
							DEBUG("#2#");
							// 此时卡片回到了标准状态，可以安全认证了
							if (DealWithCard(SelectedSnr) == MI_OK) {
								DEBUG("#3#");
								/* DealWithCard 内部会在每个上报点调用 CardMarkReported，
								 * 成功与失败均已刷新静默窗口。这里再保做一次，
								 * 用于 gunmaDeviceId == 0 等未在内部触发的情形保证不漏。 */
								CardMarkReported(SelectedSnr);
								Wdt_Feed();
								return;
							}
							Wdt_Feed();

						}
					}
				}
				// 每一轮重试也做RF场复位
				PcdAntennaOff();
				delay1ms(10);
				PcdAntennaOn();
				delay1ms(10);
				Wdt_Feed();
			}
			// 如果没有操作成功，状态设置为idle，等待下一个卡号
			gGunamICState = GUNMA_IC_STATE_IDLE;

		}
	}
}
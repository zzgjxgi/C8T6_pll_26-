#include "stm32f10x.h"
#include "stm32f10x_iwdg.h"
#include "pll_driver.h"
#include "usart1_adc.h"
#include "chip_test.h"
#include "pc_cmd.h"
#include "dac_mc144110.h"
#include "help_text.h"
#include "params.h"
#include "scan.h"
#include <stddef.h>		// 提供 NULL
#include "pin_config.h" // 集中后的引脚定义与初始化
#include "cal_flash.h"
#include "flags_manager.h" //状态标志集中管理
#include "events.h"//事件帧（错误代码）

int main(void)
{
	System_Init();
	while (1)
	{

		Cmd_Process();		   // 轮询命令模块
		Params_Tx_StateMachine();   /* CTR开始前的参数帧发送状态机 */
		//芯片调试优先，确保芯片号参数上传
		//chip_debug_last_CTR();	// 高速芯片连续调试CTR，非状态机，需要时开通并屏蔽下面的IF语句
		if (Check_Delay_Us(&chip_debug_tick, 1000)) { //观察，定时器100us 芯片连续调试CTR，非状态机
    		chip_debug_last_CTR();
			}
		chip_debug_CTC();	   // 芯片连续调试CTC，非状态机
		//
		Flags_Manager_Send();  // 请求标志帧发送
		Params_Manager_Send(); // 请求变量发送
		Events_Manager_Send();   /* ★ 请求事件帧发送 */

		if (Check_Delay_Us(&scan_tick, 2000))
			Scan_Process(); // 频谱扫频（独立计时器 scan_tick）
		if (Check_Delay_Us(&va_tick, 1000))
			Vector_Analysis_Process(); // 矢量分析（独立计时器 va_tick）
		if (Check_Delay_Us(&ffs_tick, 1000))
			Fast_Frequency_Scanning_Process(); // 快速频率扫描（独立计时器 ffs_tick）
		if (Check_Delay_Us(&vc_tick, 1500))
			Vector_Calibrate_Process(); // 矢量校准（独立计时器 vc_tick）
		if (Check_Delay_Us(&single_tick, 5000))
    		single_Scan_Process();// 单点扫描（独立计时器 vc_tick）
		IWDG_ReloadCounter();			// 喂狗
		// 保存校准数据
		if (cal_save_request)
		{
			cal_save_request = 0;
			if (Cal_Flash_Save())
			{ // 保存，校验正确后返回return 1否则0
				USART1_SendString("Cal saved to Flash\r\n");
			}
			else
			{
				USART1_SendString("Cal save failed\r\n");
			}
		}
	}
}
#include "pyro_bsp_uart.h"
#include "pyro_can_drv.h"
#include "pyro_bsp_can.h"
#include "pyro_dr16_rc_drv.h"
#include "pyro_dwt_drv.h"
#include "pyro_ins.h"
#include "pyro_supercap_drv.h"
#include "pyro_referee.h"
#include "pyro_vt03_rc_drv.h"
#include "pyro_nav.h"
#include "pyro_aim.h"
#include "pyro_core_config.h"
#include "DM_IMU_L1.h"
// #if BOARD == GIMBAL_BOARD

// #elif BOARD == CHASSIS_BOARD


// #endif

namespace pyro
{
extern "C"
{
    can_drv_t *can1_drv;
    can_drv_t *can2_drv;
    can_drv_t *can3_drv;
    ins_drv_t *ins_drv;
    ins_config_t ins_cfg;
    ins_config_t ins_cfg1;

    void pyro_init_thread(void *argument)
    {
        dwt_drv_t::init(480); // Initialize DWT at 550 MHz

        can1_drv = &bsp_can::get_can1();
        can2_drv = &bsp_can::get_can2();
        can3_drv = &bsp_can::get_can3();
        pyro::bsp_can::init_all();
        ins_cfg.direct = ins_config_t::imu_direct_t::DIRECT_2;
        

        ins_key bmikey = {.imu_id = 0, .imu_source = imu_source_t::BMI088};
        ins_drv = ins_drv_t::get_instance(bmikey);
        //ins_cfg.direct = ins_config_t::imu_direct_t::DIRECT_2;  // 根据实际安装方向选择 1-8
        imu_base_t *imu_drv1 = &BMI088_driver_t::get_instance();
        ins_drv->init(ins_cfg,imu_drv1);
       


#ifdef DR16_UART
        dr16_drv_t::instance().start();
        dr16_drv_t::instance().enable();
        DR16_UART.reset(100000, UART_WORDLENGTH_9B, UART_STOPBITS_2,
                UART_PARITY_EVEN);
        DR16_UART.enable_rx_dma();
#endif

#ifdef VT03_UART
        vt03_drv_t::instance().start();
        vt03_drv_t::instance().enable();
        VT03_UART.reset(921600, UART_WORDLENGTH_8B, UART_STOPBITS_1,
                UART_PARITY_NONE);
        VT03_UART.enable_rx_dma();
#endif

#ifdef REFEREE_UART
        REFEREE_UART.reset(115200, UART_WORDLENGTH_8B, UART_STOPBITS_1,
                           UART_PARITY_NONE);
        referee_drv_t::get_instance()->init();
#endif

#ifdef SUPERCAP_UART
        SUPERCAP_UART.reset(115200, UART_WORDLENGTH_8B, UART_STOPBITS_1,
                            UART_PARITY_NONE);
        supercap_drv_t::get_instance()->start_rx();
#endif

#ifdef AUTOAIM_UART
        // 外部自瞄/导航 UART（默认 UART7）：先建流 + 起解析线程，再使能接收
        pyro::aim_t::get_instance()->start_rx();
        AUTOAIM_UART.reset(921600, UART_WORDLENGTH_8B,
                                            UART_STOPBITS_1, UART_PARITY_NONE); // TODO 用户填实际串口/波特率（与 uart_comm.cpp 的 get_instance 保持一致）
       
        AUTOAIM_UART.enable_rx_dma();
#endif
#ifdef NAV_UART

        // 外部导航 UART（默认 UART10）：起解析任务 + 使能接收
        pyro::nav_t::get_instance()->start_rx();
        NAV_UART.reset(115200, UART_WORDLENGTH_8B,
                                            UART_STOPBITS_1, UART_PARITY_NONE); // TODO 用户填实际串口/波特率（与 uart_comm.cpp 的 get_instance 保持一致）
        NAV_UART.enable_rx_dma();

#endif
#define imu_can 1
#ifdef imu_can
        ins_key dm_imukey = {.imu_id = 0, .imu_source = imu_source_t::DM_IMU_L1};
        ins_drv_t *dm_ins = pyro::ins_drv_t::get_instance(dm_imukey);
        ins_cfg1.g_norm =    9.77556705f;
        ins_cfg1.gx_offset = -0.000402858335f;
        ins_cfg1.gy_offset = 0.000902342435f;
        ins_cfg1.gz_offset = 0.00338544487f;
        ins_cfg1.direct = ins_config_t::imu_direct_t::DIRECT_1;
        imu_base_t *imu_drv2 = new dm_imu_l1_drv_t(0x22,0x22,pyro::bsp_can::can1);
        dm_ins->init(ins_cfg1,imu_drv2);

#endif

        vTaskDelete(nullptr);
    }
}
} // namespace pyro
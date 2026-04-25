/**
 * @file    board_config.c
 * @brief   AWR6843AOP EVM 보드 설정 (Pinmux, 클럭 등)
 *
 * UART 핀은 mmWave SDK xwr68xx mmw 데모(MmwDemo_platformInit)와 동일하게 맞춤.
 * (UART_open(0)=MSS UARTA → CP2105 Enhanced COM, UART_open(1)=UARTB → Data COM)
 *
 *   MSS UARTA TX : PINN5_PADBE
 *   MSS UARTA RX : PINN4_PADBD
 *   MSS UARTB TX : PINF14_PADAJ (고속 로깅용, 현재 프로젝트는 UARTA만 사용)
 *   GPIO_2 (LED) : PINK13_PADAZ
 *   GPIO_3 (LED) : PINE13_PADAF
 */

#include <ti/drivers/pinmux/pinmux.h>
#include <ti/common/sys_common.h>
#include <ti/drivers/soc/soc.h>

void Pinmux_config(void)
{
    /* ── MSS UARTA (UART_open 인덱스 0) : User/CLI 포트 → CP2105 Enhanced COM ── */
    Pinmux_Set_OverrideCtrl(SOC_XWR68XX_PINN5_PADBE,
                            PINMUX_OUTEN_RETAIN_HW_CTRL,
                            PINMUX_INPEN_RETAIN_HW_CTRL);
    Pinmux_Set_FuncSel(SOC_XWR68XX_PINN5_PADBE,
                       SOC_XWR68XX_PINN5_PADBE_MSS_UARTA_TX);
    Pinmux_Set_OverrideCtrl(SOC_XWR68XX_PINN4_PADBD,
                            PINMUX_OUTEN_RETAIN_HW_CTRL,
                            PINMUX_INPEN_RETAIN_HW_CTRL);
    Pinmux_Set_FuncSel(SOC_XWR68XX_PINN4_PADBD,
                       SOC_XWR68XX_PINN4_PADBD_MSS_UARTA_RX);

    /* ── MSS UARTB TX (UART_open 인덱스 1) : Data 포트용 — 필요 시 사용 ── */
    Pinmux_Set_OverrideCtrl(SOC_XWR68XX_PINF14_PADAJ,
                            PINMUX_OUTEN_RETAIN_HW_CTRL,
                            PINMUX_INPEN_RETAIN_HW_CTRL);
    Pinmux_Set_FuncSel(SOC_XWR68XX_PINF14_PADAJ,
                       SOC_XWR68XX_PINF14_PADAJ_MSS_UARTB_TX);

    /* ── GPIO_2 : Green LED (PINK13, PADAZ, function 1) ── */
    Pinmux_Set_OverrideCtrl(SOC_XWR68XX_PINK13_PADAZ,
                            PINMUX_OUTEN_RETAIN_HW_CTRL,
                            PINMUX_INPEN_RETAIN_HW_CTRL);
    Pinmux_Set_FuncSel(SOC_XWR68XX_PINK13_PADAZ,
                       SOC_XWR68XX_PINK13_PADAZ_GPIO_2);

    /* ── QSPI 플래시 (Out_of_Box / mmw AOP 데모와 동일) ──
     * 외부 QSPI가 올바른 pad 기능으로 묶여 있어야 부트·런타임이 안정적임. */
    Pinmux_Set_OverrideCtrl(SOC_XWR68XX_PINR12_PADAP,
                            PINMUX_OUTEN_RETAIN_HW_CTRL,
                            PINMUX_INPEN_RETAIN_HW_CTRL);
    Pinmux_Set_FuncSel(SOC_XWR68XX_PINR12_PADAP,
                       SOC_XWR68XX_PINR12_PADAP_QSPI_CLK);

    Pinmux_Set_OverrideCtrl(SOC_XWR68XX_PINP11_PADAQ,
                            PINMUX_OUTEN_RETAIN_HW_CTRL,
                            PINMUX_INPEN_RETAIN_HW_CTRL);
    Pinmux_Set_FuncSel(SOC_XWR68XX_PINP11_PADAQ,
                       SOC_XWR68XX_PINP11_PADAQ_QSPI_CSN);

    Pinmux_Set_OverrideCtrl(SOC_XWR68XX_PINR13_PADAL,
                            PINMUX_OUTEN_RETAIN_HW_CTRL,
                            PINMUX_INPEN_RETAIN_HW_CTRL);
    Pinmux_Set_FuncSel(SOC_XWR68XX_PINR13_PADAL,
                       SOC_XWR68XX_PINR13_PADAL_QSPI_D0);

    Pinmux_Set_OverrideCtrl(SOC_XWR68XX_PINN12_PADAM,
                            PINMUX_OUTEN_RETAIN_HW_CTRL,
                            PINMUX_INPEN_RETAIN_HW_CTRL);
    Pinmux_Set_FuncSel(SOC_XWR68XX_PINN12_PADAM,
                       SOC_XWR68XX_PINN12_PADAM_QSPI_D1);

    Pinmux_Set_OverrideCtrl(SOC_XWR68XX_PINR14_PADAN,
                            PINMUX_OUTEN_RETAIN_HW_CTRL,
                            PINMUX_INPEN_RETAIN_HW_CTRL);
    Pinmux_Set_FuncSel(SOC_XWR68XX_PINR14_PADAN,
                       SOC_XWR68XX_PINR14_PADAN_QSPI_D2);

    Pinmux_Set_OverrideCtrl(SOC_XWR68XX_PINP12_PADAO,
                            PINMUX_OUTEN_RETAIN_HW_CTRL,
                            PINMUX_INPEN_RETAIN_HW_CTRL);
    Pinmux_Set_FuncSel(SOC_XWR68XX_PINP12_PADAO,
                       SOC_XWR68XX_PINP12_PADAO_QSPI_D3);

    /* ── GPIO_3 : Red LED (PINE13, PADAF, function 0) ── */
    Pinmux_Set_OverrideCtrl(SOC_XWR68XX_PINE13_PADAF,
                            PINMUX_OUTEN_RETAIN_HW_CTRL,
                            PINMUX_INPEN_RETAIN_HW_CTRL);
    Pinmux_Set_FuncSel(SOC_XWR68XX_PINE13_PADAF,
                       SOC_XWR68XX_PINE13_PADAF_GPIO_3);
}

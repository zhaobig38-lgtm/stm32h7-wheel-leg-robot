#include "bsp_usart10.h"
#include "chassisR_task.h"

extern UART_HandleTypeDef huart10;

#ifndef CONNECT_UART_INSTANCE
#if defined(UART10)
#define CONNECT_UART_INSTANCE UART10
#elif defined(USART10)
#define CONNECT_UART_INSTANCE USART10
#else
#error "Please define UART10 or USART10 for your target MCU."
#endif
#endif

typedef enum
{
	CONNECT_FRAME_HEADER_INDEX = 0U,
	CONNECT_FRAME_KEY_INDEX,
	CONNECT_FRAME_TURN_INDEX,
	CONNECT_FRAME_FRONT_INDEX,
	CONNECT_FRAME_ROLL_INDEX,
	CONNECT_FRAME_LEG_INDEX,
	CONNECT_FRAME_CHECKSUM_INDEX,
	CONNECT_FRAME_TAIL_INDEX
} connect_frame_index_t;

extern chassis_t chassis_move;
send_data_t send_data;

rev_data_t rev_data;

static uint8_t connect_rx_buf[RECEIVE_DATA_SIZE];
static volatile uint8_t connect_rx_ready = 0U;

volatile uint32_t uart10_last_error_code = 0U;
volatile uint32_t uart10_error_count = 0U;
volatile uint32_t uart10_ore_count = 0U;
volatile uint32_t uart10_fe_count = 0U;
volatile uint32_t uart10_ne_count = 0U;
volatile uint32_t uart10_pe_count = 0U;

void slope_following(float *target, float *set, float acc)
{
	if (*target > *set)
	{
		*set = *set + acc;
		if (*set >= *target)
			*set = *target;
	}
	else if (*target < *set)
	{
		*set = *set - acc;
		if (*set <= *target)
			*set = *target;
	}
}

/* ESP32 sends an 8-byte frame; checksum is the byte sum of frame[0]..frame[5]. */
static uint8_t connect_frame_checksum_at(const uint8_t *rx, uint16_t offset)
{
	uint8_t sum = 0U;

	for (uint16_t i = 0; i < RECEIVE_DATA_SIZE - 2U; i++)
	{
		sum += rx[(offset + i) % RECEIVE_DATA_SIZE];
	}
	return sum;
}

/* UART10 DMA may stop on any byte, so find and realign the valid frame first. */
static uint16_t find_valid_frame(const uint8_t *rx)
{
	for (uint16_t i = 0; i < RECEIVE_DATA_SIZE; i++)
	{
		if (rx[i] == FRAME_HEADER
			&& rx[(i + RECEIVE_DATA_SIZE - 1U) % RECEIVE_DATA_SIZE] == FRAME_TAIL
			&& rx[(i + RECEIVE_DATA_SIZE - 2U) % RECEIVE_DATA_SIZE] == connect_frame_checksum_at(rx, i))
		{
			return i;
		}
	}
	return 0xFFFF;
}

void connect_usart10_init(void)
{
	__HAL_UART_CLEAR_FLAG(&huart10, UART_CLEAR_OREF | UART_CLEAR_NEF | UART_CLEAR_PEF | UART_CLEAR_FEF);
	__HAL_UART_SEND_REQ(&huart10, UART_RXDATA_FLUSH_REQUEST);
	if (HAL_UART_Receive_DMA(&huart10, rev_data.rx, RECEIVE_DATA_SIZE) == HAL_OK)
	{
		__HAL_DMA_DISABLE_IT(huart10.hdmarx, DMA_IT_HT);
	}
}
float vel_ratio = -0.008f;
float turn_ratio = 0.02f;
float turn_ratio2 = 0.09f;
float leg_ratio = 0.00006f;
float roll_ratio = -0.00025f;

extern chassis_t chassis_move;
extern vmc_leg_t vmc;

int reverse_flag = 1;
uint8_t myflag = 0;
int reverseRoll_flag = 1;
int64_t movetime = 0;

void connect_usart10_process(void)
{
	uint8_t rx_frame[RECEIVE_DATA_SIZE];

	if (connect_rx_ready == 0U)
	{
		return;
	}

	__disable_irq();
	for (uint16_t i = 0; i < RECEIVE_DATA_SIZE; i++)
	{
		rx_frame[i] = connect_rx_buf[i];
	}
	connect_rx_ready = 0U;
	__enable_irq();
	uint16_t offset = find_valid_frame(rx_frame);
	if (offset == 0xFFFF)
	{
		return;
	}
	if (offset != 0U)
	{
		uint8_t aligned_frame[RECEIVE_DATA_SIZE];

		for (uint16_t i = 0; i < RECEIVE_DATA_SIZE; i++)
		{
			aligned_frame[i] = rx_frame[(offset + i) % RECEIVE_DATA_SIZE];
		}
		for (uint16_t i = 0; i < RECEIVE_DATA_SIZE; i++)
		{
			rx_frame[i] = aligned_frame[i];
		}
	}

	rev_data.key = rx_frame[CONNECT_FRAME_KEY_INDEX];

	/*
	 * ESP32 button command mapping:
	 *   Menu=start, View=prejump, A=jump, B=roll zero,
	 *   X=autoleg, Y=autoturn, LB=fastturn, RB=movejump.
	 */

			if (rev_data.last_key != CONNECT_KEY_START && rev_data.key == CONNECT_KEY_START && chassis_move.start_flag == 0)
			{
				// Menu key: enable/disable chassis control.
				chassis_move.start_flag = 1;
			}
			else if (rev_data.last_key != CONNECT_KEY_START && rev_data.key == CONNECT_KEY_START && chassis_move.start_flag == 1)
			{
				// Menu key: enable/disable chassis control.
				chassis_move.start_flag = 0;
				chassis_move.recover_flag = 0;
			}

			if (rev_data.last_key != CONNECT_KEY_PREJUMP && rev_data.key == CONNECT_KEY_PREJUMP && chassis_move.prejump_flag == 0)
			{
				// View key: toggle pre-jump preparation.
				chassis_move.prejump_flag = 1;
			}
			else if (rev_data.last_key != CONNECT_KEY_PREJUMP && rev_data.key == CONNECT_KEY_PREJUMP && chassis_move.prejump_flag == 1)
			{
				// View key: toggle pre-jump preparation.
				chassis_move.prejump_flag = 0;
			}

			if (rev_data.last_key != CONNECT_KEY_JUMP && rev_data.key == CONNECT_KEY_JUMP && chassis_move.prejump_flag == 1 && chassis_move.jump_flag == 0)
			{
				// A key starts jump only after View has enabled pre-jump.
				chassis_move.jump_flag = 1;
			}

			if (rev_data.last_key != CONNECT_KEY_AUTOLEG && rev_data.key == CONNECT_KEY_AUTOLEG && chassis_move.autoleg_flag == 0)
			{
				chassis_move.autoleg_flag = 1;
			}
			else if (rev_data.last_key != CONNECT_KEY_AUTOLEG && rev_data.key == CONNECT_KEY_AUTOLEG && chassis_move.autoleg_flag == 1)
			{
				chassis_move.autoleg_flag = 0;
			}

			if (rev_data.last_key != CONNECT_KEY_AUTOTURN && rev_data.key == CONNECT_KEY_AUTOTURN && chassis_move.autoturn_flag == 0)
			{
				chassis_move.autoturn_flag = 1;
			}
			else if (rev_data.last_key != CONNECT_KEY_AUTOTURN && rev_data.key == CONNECT_KEY_AUTOTURN && chassis_move.autoturn_flag == 1)
			{
				chassis_move.autoturn_flag = 0;
			}

			if (rev_data.last_key != CONNECT_KEY_FASTTURN && rev_data.key == CONNECT_KEY_FASTTURN && chassis_move.fastturn_flag == 0)
			{
				chassis_move.fastturn_flag = 1;
			}
			
			else if (rev_data.last_key != CONNECT_KEY_FASTTURN && rev_data.key == CONNECT_KEY_FASTTURN && chassis_move.fastturn_flag == 1)
			{
				chassis_move.fastturn_flag = 0;
			}

			if (rev_data.last_key != CONNECT_KEY_MOVEJUMP && rev_data.key == CONNECT_KEY_MOVEJUMP && chassis_move.movejump_flag == 0)
			{
				chassis_move.movejump_flag = 1;
			}
			else if (rev_data.last_key != CONNECT_KEY_MOVEJUMP && rev_data.key == CONNECT_KEY_MOVEJUMP && chassis_move.movejump_flag == 1)
			{
				chassis_move.movejump_flag = 0;
			}

	rev_data.last_key = rev_data.key;

		if (chassis_move.recover_flag == 0
			&& ((chassis_move.myPithR < ((-3.1415926f) / 4.0f) && chassis_move.myPithR > ((-3.1415926f) / 2.0f))
			|| (chassis_move.myPithR > (3.1415926f / 4.0f) && chassis_move.myPithR < (3.1415926f / 2.0f))))
		{
			chassis_move.recover_flag = 1;  // 需要自起
			chassis_move.leg_set = CHASSIS_LEG_LEN_DEFAULT;   // 原始腿长
			chassis_move.last_leg_set = CHASSIS_LEG_LEN_DEFAULT;
			chassis_move.leg_flag = 0;
		}

		if (chassis_move.start_flag == 1)
		{
			/*
			 * Signed axis bytes from ESP32:
			 *   front = left stick Y, turn = right stick X,
			 *   roll = left stick X, leg = -right stick Y.
			 */
			if (rx_frame[CONNECT_FRAME_HEADER_INDEX] == FRAME_HEADER)
			{
				if (rx_frame[CONNECT_FRAME_FRONT_INDEX] != 0)
				{
					chassis_move.front_flag = 1;
					chassis_move.v_set = ((float)((int8_t)rx_frame[CONNECT_FRAME_FRONT_INDEX])) * vel_ratio;
					chassis_move.x_set = chassis_move.x_set + chassis_move.v_set * 0.02f;
				}
				else
				{
					chassis_move.front_flag = 0;
					chassis_move.v_set = 0.0f;
				}

				chassis_move.last_front_flag = chassis_move.front_flag;

				if (rx_frame[CONNECT_FRAME_TURN_INDEX] != 0 || chassis_move.fastturn_flag == 1 || chassis_move.autoturn_flag == 1)
				{
					if (rx_frame[CONNECT_FRAME_TURN_INDEX] != 0)
					{
						chassis_move.turn_flag = 1;
						chassis_move.turn_set = ((float)((int8_t)rx_frame[CONNECT_FRAME_TURN_INDEX])) * turn_ratio;
					}
					else if (chassis_move.fastturn_flag == 1)
					{
						chassis_move.turn_flag = 1;
						chassis_move.turn_set = -11.43f;
					}
					else if (chassis_move.autoturn_flag == 1)
					{
						chassis_move.turn_flag = 1;
						chassis_move.turn_set = 6.35f;
					}
				}
				else
				{
					chassis_move.turn_flag = 0;
				}

				if (chassis_move.last_turn_flag == 1 && chassis_move.turn_flag == 0)
				{
					chassis_move.turn_set = chassis_move.total_yaw;
				}

				chassis_move.last_turn_flag = chassis_move.turn_flag;

				if (chassis_move.autoleg_flag == 0)
				{
					chassis_move.leg_set = chassis_move.leg_set + ((float)((int8_t)rx_frame[CONNECT_FRAME_LEG_INDEX])) * leg_ratio;
				}
				else
				{
					if ((vmc.right_len + vmc.left_len) / 2.0f > CHASSIS_LEG_LEN_MIN_SAFE && reverse_flag == 1)
					{
						reverse_flag = -1;
					}
					else if ((vmc.right_len + vmc.left_len) / 2.0f < CHASSIS_LEG_LEN_MIN_SAFE && reverse_flag == -1)
					{
						reverse_flag = 1;
					}

					chassis_move.leg_set = chassis_move.leg_set + 0.001f * reverse_flag;
				}

				chassis_move.roll_set = chassis_move.roll_set + ((float)((int8_t)rx_frame[CONNECT_FRAME_ROLL_INDEX])) * roll_ratio;
				mySaturate(&chassis_move.roll_set, -0.19f, 0.19f);
				
				mySaturate(&chassis_move.leg_set, CHASSIS_LEG_LEN_MIN_SAFE, CHASSIS_LEG_LEN_MAX_SAFE);

				if (fabsf(chassis_move.last_leg_set - chassis_move.leg_set) > 0.0001f)
				{
					// 遥控器控制腿长在变化
					// 为1标志着遥控器在控制腿长伸缩，根据这个标志可以不进行离地检测
					chassis_move.leg_flag = 1;
				}
				else
				{
					chassis_move.leg_flag = 0;
				}

				chassis_move.last_leg_set = chassis_move.leg_set;
			}

			if (chassis_move.movejump_flag == 1)
			{
				chassis_move.v_set = 100.0f * vel_ratio;
				chassis_move.x_set = chassis_move.x_set + chassis_move.v_set * 0.02f;
				movetime++;

				if (movetime > 50)
				{
					movetime = 0;
					chassis_move.jump_flag = 1;
					// chassis_move.v_set = 0.0f;
					chassis_move.movejump_flag = 0;
				}
			}
		}

		if (rev_data.key == CONNECT_KEY_ROLL_ZERO)
		{
			chassis_move.roll_set = 0.0f;
		}

}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
	if (huart->Instance == CONNECT_UART_INSTANCE)
	{
		for (uint16_t i = 0; i < RECEIVE_DATA_SIZE; i++)
		{
			connect_rx_buf[i] = rev_data.rx[i];
		}
		connect_rx_ready = 1U;
	}
}
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
	if (huart->Instance == CONNECT_UART_INSTANCE)
	{
		uint32_t error_code = huart->ErrorCode;

		uart10_last_error_code = error_code;
		uart10_error_count++;
		if ((error_code & HAL_UART_ERROR_ORE) != 0U) uart10_ore_count++;
		if ((error_code & HAL_UART_ERROR_FE) != 0U) uart10_fe_count++;
		if ((error_code & HAL_UART_ERROR_NE) != 0U) uart10_ne_count++;
		if ((error_code & HAL_UART_ERROR_PE) != 0U) uart10_pe_count++;

		HAL_UART_AbortReceive(huart);
		__HAL_UART_CLEAR_FLAG(huart, UART_CLEAR_OREF | UART_CLEAR_NEF | UART_CLEAR_PEF | UART_CLEAR_FEF);
		__HAL_UART_SEND_REQ(huart, UART_RXDATA_FLUSH_REQUEST);
		if (HAL_UART_Receive_DMA(huart, rev_data.rx, RECEIVE_DATA_SIZE) == HAL_OK)
		{
			__HAL_DMA_DISABLE_IT(huart->hdmarx, DMA_IT_HT);
		}
	}
}

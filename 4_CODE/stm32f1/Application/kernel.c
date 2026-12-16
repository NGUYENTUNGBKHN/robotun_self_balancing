/*
****************************************************************************************************************
 * @file       kernel.c
 * @brief      
 * @date       2026/12/14
 * @author     [Gentantun] (nguyenthanhtung8196@gmail.com)
 * @details    
 * @ref        
 * @copyright  Copyright (c) 2026 RoboTun
****************************************************************************************************************
*/
/***************************************************************************************************************
**                                                   INCLUDES
***************************************************************************************************************/
#include "kernel.h"
#include "common.h"
/***************************************************************************************************************
**                                         EXTERNAL FUNCTION PROTOTYPES
***************************************************************************************************************/
TX_QUEUE    MAIN_QUEUE;
TX_QUEUE    COM_QUEUE;
TX_QUEUE    DISPLAY_QUEUE;

/***************************************************************************************************************
**                                        EXTERNAL VARIABLE DECLARATIONS
***************************************************************************************************************/

extern void main_task(ULONG thread_input);
extern void com_task(ULONG thread_input);
extern void display_task(ULONG thread_input);
/***************************************************************************************************************
**                                          INTERNAL MACRO DEFINITIONS
***************************************************************************************************************/
static TX_BYTE_POOL robotun_byte_pool;
static TX_THREAD    main_thread;
static TX_THREAD    com_thread;
static TX_THREAD    display_thread;
UCHAR                   memory_area[TOTAL_BYTE_POOL_SIZE];
/***************************************************************************************************************
**                                         COMMON VARIABLE DEFINITIONS
***************************************************************************************************************/


/***************************************************************************************************************
**                                        INTERNAL VARIABLE DEFINITIONS
***************************************************************************************************************/


/***************************************************************************************************************
**                                         INTERNAL FUNCTION PROTOTYPES
***************************************************************************************************************/


/***************************************************************************************************************
**                                             FUNCTION DEFINITIONS
***************************************************************************************************************/

/**
 * @brief  ThreadX application-define callback.
 *         Creates memory byte pool and initial threads.
 * @param  first_unused_memory  Passed by ThreadX low-level init.
 */
void tx_application_define(void *first_unused_memory)
{
    CHAR *pointer = TX_NULL;
    (void)first_unused_memory;

    /* Create byte memory pool */
    tx_byte_pool_create(&robotun_byte_pool, "byte pool 0", memory_area, TOTAL_BYTE_POOL_SIZE);

    /* Create main task */
    tx_byte_allocate(&robotun_byte_pool, (VOID **)&pointer, MAIN_STACK_SIZE, TX_NO_WAIT);
    tx_thread_create(&main_thread, "main_task", main_task, 0UL,
                     pointer, MAIN_STACK_SIZE,
                     1U, 1U, TX_NO_TIME_SLICE, TX_AUTO_START);

    /* Create com task */
    tx_byte_allocate(&robotun_byte_pool, (VOID **)&pointer, COM_STACK_SIZE, TX_NO_WAIT);
    tx_thread_create(&com_thread, "com_task", com_task, 1UL,
                     pointer, COM_STACK_SIZE,
                     2U, 2U, 4U, TX_AUTO_START);

    /* Create display task */
    tx_byte_allocate(&robotun_byte_pool, (VOID **)&pointer, DISLAY_STACK_SIZE, TX_NO_WAIT);
    tx_thread_create(&display_thread, "display_task", display_task, 1UL,
                     pointer, DISLAY_STACK_SIZE,
                     16U, 16U, 4U, TX_AUTO_START);

    /* QUEUE */
    tx_byte_allocate(&robotun_byte_pool, (VOID **)&pointer, QUEUE_SIZE*sizeof(ULONG), TX_NO_WAIT);
    tx_queue_create(&MAIN_QUEUE, "main_queue", TX_1_ULONG, pointer, QUEUE_SIZE*sizeof(ULONG));

    tx_byte_allocate(&robotun_byte_pool, (VOID **)&pointer, QUEUE_SIZE*sizeof(ULONG), TX_NO_WAIT);
    tx_queue_create(&COM_QUEUE, "com_queue", TX_1_ULONG, pointer, QUEUE_SIZE*sizeof(ULONG));
    
    tx_byte_allocate(&robotun_byte_pool, (VOID **)&pointer, QUEUE_SIZE*sizeof(ULONG), TX_NO_WAIT); 
    tx_queue_create(&DISPLAY_QUEUE, "display_queue", TX_1_ULONG, pointer, QUEUE_SIZE*sizeof(ULONG));

    TRACE_INFO("OS init done.\n");
}

/***************************************************************************************************************
**                                                End of file
***************************************************************************************************************/


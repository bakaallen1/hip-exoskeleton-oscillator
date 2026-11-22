/**
  ******************************************************************************
  * @file    User_main.c
  * @brief   保留原例程入口，具体控制位于 Application/Core。
  ******************************************************************************
  */

#include "User_main.h"

void User_main(void)
{
    HipExoApp_Run();
}

void HipExo_Debug_GetSnapshot(HipExoControl_DebugSnapshot *snapshot)
{
    HipExoApp_GetSnapshot(snapshot);
}

/**
  ******************************************************************************
  * @file    User_main.h
  * @brief   原例程用户入口的兼容接口。
  ******************************************************************************
  */

#ifndef USER_MAIN_H
#define USER_MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

#include "HipExoApp.h"

void User_main(void);
void HipExo_Debug_GetSnapshot(HipExoControl_DebugSnapshot *snapshot);

#ifdef __cplusplus
}
#endif

#endif

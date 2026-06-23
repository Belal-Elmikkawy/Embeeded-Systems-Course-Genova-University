/*
 * File:   scheduler.c
 * Author: Belal Elmikkawy (ID: 8164102) && Mahmoud Elderiny   (ID: S7187094)
 * Group: 13
 *
 */

#include "scheduler.h"

/// Run each enabled task whose period has elapsed, then reset its counter.
void scheduler(heartbeat schedInfo[], int nTasks) {
  int i;
  for (i = 0; i < nTasks; i++) {
    schedInfo[i].n++;
    if (schedInfo[i].enable == 1 && schedInfo[i].n >= schedInfo[i].N) {
      schedInfo[i].f(schedInfo[i].params);
      schedInfo[i].n = 0;
    }
  }
}

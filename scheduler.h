/*
 * File:   scheduler.h
 * Author: Belal Elmikkawy (ID: 8164102) && Mahmoud Elderiny   (ID: S7187094)
 * Group: 13
 *
 */

#ifndef SHEDULER_H
#define	SHEDULER_H


#define n_tasks 9
#define MAX_TASKS 15

// One scheduled task: runs f() every N heartbeats when enabled.
typedef struct {
  int n;            // heartbeats since last run
  int N;            // period in heartbeats
  int enable;
  void (*f)(void *);
  void* params;
} heartbeat;


/// Run all due tasks for this heartbeat.
void scheduler(heartbeat schedInfo[], int nTasks);

#endif	/* SHEDULER_H */

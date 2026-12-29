/* IEEE Std 1800 VPI: arm one cbNextSimTime from the settled time slot. */
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <vpi_user.h>

static uint64_t tick(const s_vpi_time *time) {
    return ((uint64_t)time->high << 32) | time->low;
}

static PLI_INT32 next_time(p_cb_data cb) {
    s_vpi_time now = {.type = vpiSimTime};
    vpi_get_time(NULL, &now);
    if (cb->time && cb->time->type == vpiSimTime) {
        printf("NEXT callback=%" PRIu64, tick(cb->time));
    } else {
        printf("NEXT callback=unavailable");
    }
    printf(" now=%" PRIu64 "\n", tick(&now));
    return 0;
}

static PLI_INT32 arm(PLI_BYTE8 *unused) {
    (void)unused;
    static s_vpi_time stamp = {.type = vpiSimTime};
    s_cb_data cb = {.reason = cbNextSimTime, .cb_rtn = next_time, .time = &stamp};
    if (!vpi_register_cb(&cb)) {
        fputs("could not register cbNextSimTime\n", stderr);
        exit(EXIT_FAILURE);
    }
    return 0;
}

static void register_task(void) {
    s_vpi_systf_data task = {.type = vpiSysTask, .tfname = "$arm_next_time", .calltf = arm};
    vpi_register_systf(&task);
}

void (*vlog_startup_routines[])(void) = {register_task, NULL};

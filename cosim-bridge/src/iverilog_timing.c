/*
 * IEEE Std 1800-2017 Verilog Procedural Interface timing callbacks for the external
 * Icarus process. The generated Verilog owns the command and reply streams.
 * This module uses the simulator's exported VPI ABI without linking its
 * libraries or including its headers.
 */
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef void *Handle;

typedef struct {
    int type;
    uint32_t high, low;
    double real;
} SimTime;

typedef struct {
    int format;
    union {
        char *string;
        int integer;
        double real;
        void *pointer;
    } value;
} SimValue;

typedef struct Callback Callback;
struct Callback {
    int reason;
    int (*run)(Callback *);
    Handle object;
    SimTime *time;
    SimValue *value;
    int index;
    const char *data;
};

extern Handle vpi_register_cb(Callback *);
extern Handle vpi_handle_by_name(const char *, Handle);
extern void vpi_get_time(Handle, SimTime *);
extern void vpi_get_value(Handle, SimValue *);
extern Handle vpi_put_value(Handle, SimValue *, SimTime *, int);

enum {
    VALUE_CHANGE = 1,
    AT_START_OF_TIME = 5,
    READ_WRITE_SYNC = 6,
    START_OF_SIMULATION = 11,
    BINARY_STRING = 1,
    SIM_TIME = 2,
    NO_DELAY = 1,
};

typedef struct {
    Handle live;
    Handle staged;
} Input;

static Input *inputs;
static size_t input_count, inout_count;
static Handle request, ready, target;

/* An inout port: the design's drive of it (source), the harness copy of that
 * drive (raw), and the last observed levels delivered, `z` where unbound. */
typedef struct {
    size_t input;
    Handle source;
    Handle raw;
    char *observed;
} Inout;

static Inout *inouts;

static void put(Handle signal, char *bits) {
    SimValue value = {.format = BINARY_STRING, .value.string = bits};
    vpi_put_value(signal, &value, NULL, NO_DELAY);
}

static char *bits(Handle signal) {
    SimValue value = {.format = BINARY_STRING};
    vpi_get_value(signal, &value);
    return value.value.string;
}

/* The active and nonblocking queues have drained. Wake the testbench in
 * this slot so it can emit the exchange and park without advancing time. */
static int report(Callback *callback) {
    (void)callback;
    put(ready, bits(request));
    return 0;
}

static char *copy(const char *text) {
    char *result = malloc(strlen(text) + 1);
    if (result == NULL) {
        fputs("cannot allocate an Icarus boundary value\n", stderr);
        exit(EXIT_FAILURE);
    }
    return strcpy(result, text);
}

/* What the design reads on an inout port: the observed level of each bound
 * bit, and its own drive of the others. */
static void compose(const Inout *port) {
    char *level = copy(port->observed);
    const char *drive_bits = bits(port->source);
    for (size_t i = 0; level[i] != '\0' && drive_bits[i] != '\0'; ++i) {
        if (level[i] == 'z' || level[i] == 'Z') {
            level[i] = drive_bits[i];
        }
    }
    put(inputs[port->input].live, level);
    free(level);
}

static int drive(Callback *callback) {
    (void)callback;
    size_t ordinary = input_count - inout_count;
    for (size_t i = 0; i < ordinary; ++i) {
        put(inputs[i].live, bits(inputs[i].staged));
    }
    for (size_t p = 0; p < inout_count; ++p) {
        free(inouts[p].observed);
        inouts[p].observed = copy(bits(inputs[inouts[p].input].staged));
        compose(&inouts[p]);
    }

    SimTime now = {.type = SIM_TIME};
    Callback sync = {.reason = READ_WRITE_SYNC, .run = report, .time = &now};
    vpi_register_cb(&sync);
    return 0;
}

static int schedule(Callback *callback) {
    (void)callback;
    SimTime now = {.type = SIM_TIME};
    vpi_get_time(NULL, &now);
    uint64_t current = ((uint64_t)now.high << 32) | now.low;
    uint64_t landing = strtoull(bits(target), NULL, 2);
    if (landing == current) {
        return drive(NULL);
    }

    /* This callback takes an absolute tick and runs before active events
     * already queued for that time slot. */
    SimTime at = {.type = SIM_TIME, .high = landing >> 32, .low = landing};
    Callback begin = {.reason = AT_START_OF_TIME, .run = drive, .time = &at};
    vpi_register_cb(&begin);
    return 0;
}

/* The design changed its drive: record it at once, so a pulse that ends in
 * the same time step is reported too. The callback's user data is the port. */
static int source_changed(Callback *callback) {
    const Inout *port = (const Inout *)(const void *)callback->data;
    put(port->raw, bits(port->source));
    if (port->observed != NULL) {
        compose(port);
    }
    return 0;
}

static void watch(size_t p) {
    static SimTime time = {.type = SIM_TIME};
    static SimValue value = {.format = BINARY_STRING};
    char name[64];
    snprintf(name, sizeof(name), "cosim_top.cosim_src%zu", p);
    inouts[p].source = vpi_handle_by_name(name, NULL);
    snprintf(name, sizeof(name), "cosim_top.cosim_raw%zu", p);
    inouts[p].raw = vpi_handle_by_name(name, NULL);
    inouts[p].input = input_count - inout_count + p;
    put(inouts[p].raw, bits(inouts[p].source));
    Callback change = {.reason = VALUE_CHANGE, .run = source_changed,
                       .object = inouts[p].source, .time = &time,
                       .value = &value, .data = (const char *)&inouts[p]};
    vpi_register_cb(&change);
}

static int setup(Callback *callback) {
    (void)callback;
    request = vpi_handle_by_name("cosim_top.cosim_request", NULL);
    ready = vpi_handle_by_name("cosim_top.cosim_ready", NULL);
    target = vpi_handle_by_name("cosim_top.cosim_tick", NULL);
    put(request, "0");
    put(ready, "0");

    Handle count = vpi_handle_by_name("cosim_top.COSIM_INPUT_PORTS", NULL);
    input_count = strtoull(bits(count), NULL, 2);
    if (input_count != 0) {
        inputs = calloc(input_count, sizeof(*inputs));
        if (inputs == NULL) {
            fputs("cannot allocate Icarus boundary handles\n", stderr);
            exit(EXIT_FAILURE);
        }
    }
    for (size_t i = 0; i < input_count; ++i) {
        char name[64];
        snprintf(name, sizeof(name), "cosim_top.cosim_in%zu", i);
        inputs[i].live = vpi_handle_by_name(name, NULL);
        snprintf(name, sizeof(name), "cosim_top.cosim_stage%zu", i);
        inputs[i].staged = vpi_handle_by_name(name, NULL);
    }

    Callback change = {.reason = VALUE_CHANGE, .run = schedule, .object = request};
    vpi_register_cb(&change);

    count = vpi_handle_by_name("cosim_top.COSIM_INOUT_PORTS", NULL);
    inout_count = strtoull(bits(count), NULL, 2);
    if (inout_count != 0) {
        inouts = calloc(inout_count, sizeof(*inouts));
        if (inouts == NULL) {
            fputs("cannot allocate Icarus boundary handles\n", stderr);
            exit(EXIT_FAILURE);
        }
    }
    for (size_t p = 0; p < inout_count; ++p) {
        watch(p);
    }
    return 0;
}

static void register_timing(void) {
    Callback start = {.reason = START_OF_SIMULATION, .run = setup};
    vpi_register_cb(&start);
}

void (*vlog_startup_routines[])(void) = {register_timing, NULL};

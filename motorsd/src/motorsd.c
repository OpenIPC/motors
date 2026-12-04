#define _GNU_SOURCE

#include "motors_driver.h"

#include <errno.h>
#include <fcntl.h>
#include <json-c/json.h>
#include <poll.h>
#include <signal.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/time.h>
#include <sys/wait.h>
#include <sys/un.h>
#include <limits.h>
#include <time.h>
#include <unistd.h>

#define CLIENT_MAX 16
#define MESSAGE_MAX 32768
#define POLL_INTERVAL_MS 20
#define DRIVER_RESTART_MAX 3
#define PTZ_POS_TMP_DEFAULT "/tmp/ptz_pos.conf"
#define PTZ_POS_ETC_DEFAULT "/etc/ptz_pos.conf"
#define PTZ_LIMITS_ETC_DEFAULT "/etc/motorsd/limits.conf"

enum client_role {
    ROLE_NONE = 0,
    ROLE_AUTOMATION = 1,
    ROLE_AF = 2,
    ROLE_MANUAL = 3,
    ROLE_SAFETY = 4,
};

struct client {
    int fd;
    enum client_role lease_role[MOTORS_AXIS_COUNT];
    bool subscribed;
    uint32_t leases;
    uint32_t active;
    uint64_t lease_deadline_ms[MOTORS_AXIS_COUNT];
};

struct daemon_state {
    int server;
    char socket_path[sizeof(((struct sockaddr_un *)0)->sun_path)];
    const char *pos_tmp_path;
    const char *pos_etc_path;
    const char *limits_etc_path;
    int driver_fd;
    pid_t driver_pid;
    const char *driver_path;
    const char *driver_configuration;
    bool driver_ready;
    uint64_t next_recovery_ms;
    double zoom_magnification;
    uint64_t zoom_observed_mono_ms;
    long pos_ms[MOTORS_AXIS_COUNT];
    long persisted_pos_ms[MOTORS_AXIS_COUNT];
    bool has_persisted_pos;
    bool pos_trusted;
    bool axis_moving[MOTORS_AXIS_COUNT];
    int axis_dir[MOTORS_AXIS_COUNT];
    uint64_t axis_move_start_ms[MOTORS_AXIS_COUNT];
    unsigned axis_move_dur_ms[MOTORS_AXIS_COUNT];
    unsigned axis_move_speed[MOTORS_AXIS_COUNT];
    bool limit_enabled[MOTORS_AXIS_COUNT];
    long limit_min_ms[MOTORS_AXIS_COUNT];
    long limit_max_ms[MOTORS_AXIS_COUNT];
    bool hard_limit_enabled[MOTORS_AXIS_COUNT];
    long hard_limit_min_ms[MOTORS_AXIS_COUNT];
    long hard_limit_max_ms[MOTORS_AXIS_COUNT];
    unsigned default_speed[MOTORS_AXIS_COUNT];
    uint64_t last_ram_flush_ms;
    struct motors_driver_caps caps;
    struct client clients[CLIENT_MAX];
};

static volatile sig_atomic_t stop_requested;
static unsigned driver_request_id;

static void handle_driver_event(struct daemon_state *state,
                                struct json_object *event);
static int start_driver(struct daemon_state *state, const char *path,
                        const char *configuration);
static void reap_driver(struct daemon_state *state);

static uint64_t now_ms(void) {
    struct timespec value;
    clock_gettime(CLOCK_MONOTONIC, &value);
    return (uint64_t)value.tv_sec * 1000U + (uint64_t)value.tv_nsec / 1000000U;
}

static void on_signal(int signal_number) {
    (void)signal_number;
    stop_requested = 1;
}

static const char *axis_name(enum motors_axis axis) {
    static const char *const names[] = {"pan", "tilt", "zoom", "focus", "iris"};
    return axis < MOTORS_AXIS_COUNT ? names[axis] : "unknown";
}

static int parse_axis(const char *name, enum motors_axis *axis) {
    if (!name || !axis) return -1;
    for (unsigned i = 0; i < MOTORS_AXIS_COUNT; ++i) {
        if (!strcmp(name, axis_name((enum motors_axis)i))) {
            *axis = (enum motors_axis)i;
            return 0;
        }
    }
    return -1;
}

static enum client_role parse_role(const char *name) {
    if (!name) return ROLE_NONE;
    if (!strcmp(name, "automation")) return ROLE_AUTOMATION;
    if (!strcmp(name, "af")) return ROLE_AF;
    if (!strcmp(name, "manual")) return ROLE_MANUAL;
    if (!strcmp(name, "safety")) return ROLE_SAFETY;
    return ROLE_NONE;
}

static const char *role_name(enum client_role role) {
    switch (role) {
    case ROLE_AUTOMATION: return "automation";
    case ROLE_AF: return "af";
    case ROLE_MANUAL: return "manual";
    case ROLE_SAFETY: return "safety";
    default: return "none";
    }
}

static const char *json_string(struct json_object *request, const char *key) {
    struct json_object *value = NULL;
    if (!json_object_object_get_ex(request, key, &value) ||
        !json_object_is_type(value, json_type_string))
        return NULL;
    return json_object_get_string(value);
}

static int json_uint(struct json_object *request, const char *key, unsigned *result) {
    struct json_object *value = NULL;
    if (!json_object_object_get_ex(request, key, &value) ||
        !json_object_is_type(value, json_type_int))
        return -1;
    int64_t number = json_object_get_int64(value);
    if (number < 0 || number > UINT32_MAX) return -1;
    *result = (unsigned)number;
    return 0;
}

static int json_long(struct json_object *request, const char *key, long *result) {
    struct json_object *value = NULL;
    if (!json_object_object_get_ex(request, key, &value) ||
        !json_object_is_type(value, json_type_int))
        return -1;
    int64_t v = json_object_get_int64(value);
    if (v < (int64_t)LONG_MIN || v > (int64_t)LONG_MAX) return -1;
    *result = (long)v;
    return 0;
}

static int json_long_opt(struct json_object *request, const char *key, long *result, bool *present) {
    struct json_object *value = NULL;
    *present = json_object_object_get_ex(request, key, &value);
    if (!*present) return 0;
    return json_long(request, key, result);
}

static int json_bool_val(struct json_object *request, const char *key, bool *result) {
    struct json_object *value = NULL;
    if (!json_object_object_get_ex(request, key, &value) ||
        !json_object_is_type(value, json_type_boolean))
        return -1;
    *result = json_object_get_boolean(value);
    return 0;
}

static double axis_speed_scale(const struct daemon_state *state, enum motors_axis axis, unsigned speed) {
    unsigned base = (axis < MOTORS_AXIS_COUNT && state->default_speed[axis] > 0)
                        ? state->default_speed[axis]
                        : 63U;
    unsigned eff = (speed > 0) ? speed : base;
    if (eff > 63U) eff = 63U;
    return (double)eff / (double)base;
}

static int direction_sign(enum motors_axis axis, const char *direction) {
    if (!direction) return 0;
    if (axis == MOTORS_AXIS_PAN) {
        if (!strcmp(direction, "right")) return 1;
        if (!strcmp(direction, "left")) return -1;
    } else if (axis == MOTORS_AXIS_TILT) {
        if (!strcmp(direction, "up")) return 1;
        if (!strcmp(direction, "down")) return -1;
    } else if (axis == MOTORS_AXIS_FOCUS) {
        if (!strcmp(direction, "far")) return 1;
        if (!strcmp(direction, "near")) return -1;
    }
    return 0;
}

static bool axis_effective_bounds(const struct daemon_state *state, enum motors_axis axis,
                                  long *out_min, long *out_max) {
    if (axis != MOTORS_AXIS_PAN && axis != MOTORS_AXIS_TILT) return false;
    bool has = false;
    long lo = 0, hi = 0;
    if (state->limit_enabled[axis] && state->limit_min_ms[axis] <= state->limit_max_ms[axis]) {
        lo = state->limit_min_ms[axis];
        hi = state->limit_max_ms[axis];
        has = true;
    }
    if (state->hard_limit_enabled[axis] &&
        state->hard_limit_min_ms[axis] <= state->hard_limit_max_ms[axis]) {
        if (!has) {
            lo = state->hard_limit_min_ms[axis];
            hi = state->hard_limit_max_ms[axis];
            has = true;
        } else {
            if (state->hard_limit_min_ms[axis] > lo) lo = state->hard_limit_min_ms[axis];
            if (state->hard_limit_max_ms[axis] < hi) hi = state->hard_limit_max_ms[axis];
        }
    }
    if (!has) return false;
    *out_min = lo;
    *out_max = hi;
    return true;
}

static long clamp_axis_pos(const struct daemon_state *state, enum motors_axis axis, long val) {
    long lo = 0, hi = 0;
    if (axis_effective_bounds(state, axis, &lo, &hi) && lo <= hi) {
        if (val < lo) return lo;
        if (val > hi) return hi;
    }
    return val;
}

static void ensure_parent_dir(const char *path) {
    if (!path || !*path) return;
    char dir[512];
    snprintf(dir, sizeof(dir), "%s", path);
    char *slash = strrchr(dir, '/');
    if (!slash || slash == dir) return;
    *slash = '\0';
    for (char *p = dir + 1; *p; ++p) {
        if (*p == '/') {
            *p = '\0';
            (void)mkdir(dir, 0755);
            *p = '/';
        }
    }
    (void)mkdir(dir, 0755);
}

static bool write_pos_file(const char *path, long pan, long tilt, long focus) {
    if (!path || !*path) return true;
    ensure_parent_dir(path);
    char tmp[512];
    if (snprintf(tmp, sizeof(tmp), "%s.tmp", path) >= (int)sizeof(tmp)) return false;
    FILE *f = fopen(tmp, "w");
    if (!f) return false;
    int nw = fprintf(f, "PAN_MS=%ld\nTILT_MS=%ld\nFOCUS_MS=%ld\n", pan, tilt, focus);
    int cr = fclose(f);
    if (nw < 0 || cr != 0) {
        unlink(tmp);
        return false;
    }
    if (rename(tmp, path) != 0) {
        unlink(tmp);
        return false;
    }
    return true;
}

static bool pos_flush(struct daemon_state *state, bool persist) {
    long p = state->pos_ms[MOTORS_AXIS_PAN];
    long t = state->pos_ms[MOTORS_AXIS_TILT];
    long f = state->pos_ms[MOTORS_AXIS_FOCUS];
    (void)write_pos_file(state->pos_tmp_path, p, t, f);
    if (persist &&
        (!state->has_persisted_pos ||
         state->persisted_pos_ms[MOTORS_AXIS_PAN] != p ||
         state->persisted_pos_ms[MOTORS_AXIS_TILT] != t ||
         state->persisted_pos_ms[MOTORS_AXIS_FOCUS] != f)) {
        if (!write_pos_file(state->pos_etc_path, p, t, f)) return false;
        state->persisted_pos_ms[MOTORS_AXIS_PAN] = p;
        state->persisted_pos_ms[MOTORS_AXIS_TILT] = t;
        state->persisted_pos_ms[MOTORS_AXIS_FOCUS] = f;
        state->has_persisted_pos = true;
    }
    return true;
}

static void pos_load(struct daemon_state *state) {
    const char *path = (access(state->pos_tmp_path, R_OK) == 0)
                           ? state->pos_tmp_path
                           : state->pos_etc_path;
    FILE *f = path ? fopen(path, "r") : NULL;
    if (!f) return;
    char line[128];
    while (fgets(line, sizeof(line), f)) {
        long v = 0;
        if (sscanf(line, "PAN_MS=%ld", &v) == 1) state->pos_ms[MOTORS_AXIS_PAN] = v;
        else if (sscanf(line, "TILT_MS=%ld", &v) == 1) state->pos_ms[MOTORS_AXIS_TILT] = v;
        else if (sscanf(line, "FOCUS_MS=%ld", &v) == 1) state->pos_ms[MOTORS_AXIS_FOCUS] = v;
    }
    fclose(f);
    pos_flush(state, false);
}

static void limits_load(struct daemon_state *state) {
    FILE *f = state->limits_etc_path ? fopen(state->limits_etc_path, "r") : NULL;
    if (!f) return;
    char line[128];
    while (fgets(line, sizeof(line), f)) {
        long v = 0;
        if (sscanf(line, "PAN_LIMIT_ENABLED=%ld", &v) == 1)
            state->limit_enabled[MOTORS_AXIS_PAN] = (v != 0);
        else if (sscanf(line, "PAN_MIN_MS=%ld", &v) == 1)
            state->limit_min_ms[MOTORS_AXIS_PAN] = v;
        else if (sscanf(line, "PAN_MAX_MS=%ld", &v) == 1)
            state->limit_max_ms[MOTORS_AXIS_PAN] = v;
        else if (sscanf(line, "TILT_LIMIT_ENABLED=%ld", &v) == 1)
            state->limit_enabled[MOTORS_AXIS_TILT] = (v != 0);
        else if (sscanf(line, "TILT_MIN_MS=%ld", &v) == 1)
            state->limit_min_ms[MOTORS_AXIS_TILT] = v;
        else if (sscanf(line, "TILT_MAX_MS=%ld", &v) == 1)
            state->limit_max_ms[MOTORS_AXIS_TILT] = v;
        else if (sscanf(line, "HARD_PAN_ENABLED=%ld", &v) == 1)
            state->hard_limit_enabled[MOTORS_AXIS_PAN] = (v != 0);
        else if (sscanf(line, "HARD_PAN_MIN_MS=%ld", &v) == 1)
            state->hard_limit_min_ms[MOTORS_AXIS_PAN] = v;
        else if (sscanf(line, "HARD_PAN_MAX_MS=%ld", &v) == 1)
            state->hard_limit_max_ms[MOTORS_AXIS_PAN] = v;
        else if (sscanf(line, "HARD_TILT_ENABLED=%ld", &v) == 1)
            state->hard_limit_enabled[MOTORS_AXIS_TILT] = (v != 0);
        else if (sscanf(line, "HARD_TILT_MIN_MS=%ld", &v) == 1)
            state->hard_limit_min_ms[MOTORS_AXIS_TILT] = v;
        else if (sscanf(line, "HARD_TILT_MAX_MS=%ld", &v) == 1)
            state->hard_limit_max_ms[MOTORS_AXIS_TILT] = v;
    }
    fclose(f);
}

static int limits_save(const struct daemon_state *state) {
    if (!state->limits_etc_path || !*state->limits_etc_path) return 0;
    ensure_parent_dir(state->limits_etc_path);
    char tmp[512];
    if (snprintf(tmp, sizeof(tmp), "%s.tmp", state->limits_etc_path) >= (int)sizeof(tmp))
        return -1;
    FILE *f = fopen(tmp, "w");
    if (!f) return -1;
    int nw = fprintf(f,
                     "PAN_LIMIT_ENABLED=%d\nPAN_MIN_MS=%ld\nPAN_MAX_MS=%ld\n"
                     "TILT_LIMIT_ENABLED=%d\nTILT_MIN_MS=%ld\nTILT_MAX_MS=%ld\n"
                     "HARD_PAN_ENABLED=%d\nHARD_PAN_MIN_MS=%ld\nHARD_PAN_MAX_MS=%ld\n"
                     "HARD_TILT_ENABLED=%d\nHARD_TILT_MIN_MS=%ld\nHARD_TILT_MAX_MS=%ld\n",
                     state->limit_enabled[MOTORS_AXIS_PAN] ? 1 : 0,
                     state->limit_min_ms[MOTORS_AXIS_PAN],
                     state->limit_max_ms[MOTORS_AXIS_PAN],
                     state->limit_enabled[MOTORS_AXIS_TILT] ? 1 : 0,
                     state->limit_min_ms[MOTORS_AXIS_TILT],
                     state->limit_max_ms[MOTORS_AXIS_TILT],
                     state->hard_limit_enabled[MOTORS_AXIS_PAN] ? 1 : 0,
                     state->hard_limit_min_ms[MOTORS_AXIS_PAN],
                     state->hard_limit_max_ms[MOTORS_AXIS_PAN],
                     state->hard_limit_enabled[MOTORS_AXIS_TILT] ? 1 : 0,
                     state->hard_limit_min_ms[MOTORS_AXIS_TILT],
                     state->hard_limit_max_ms[MOTORS_AXIS_TILT]);
    int cr = fclose(f);
    if (nw < 0 || cr != 0) {
        unlink(tmp);
        return -1;
    }
    if (rename(tmp, state->limits_etc_path) != 0) {
        unlink(tmp);
        return -1;
    }
    return 0;
}

static bool integrate_axis(struct daemon_state *state, enum motors_axis axis,
                           uint64_t now, bool finish) {
    if (!state->axis_moving[axis]) return false;
    uint64_t elapsed = (now > state->axis_move_start_ms[axis])
                           ? (now - state->axis_move_start_ms[axis])
                           : 0U;
    if (state->axis_move_dur_ms[axis] > 0 &&
        elapsed > state->axis_move_dur_ms[axis]) {
        elapsed = state->axis_move_dur_ms[axis];
    }
    long delta = (long)((double)elapsed * axis_speed_scale(state, axis, state->axis_move_speed[axis]) + 0.5);
    if (delta > 0) {
        long next = state->pos_ms[axis] + (long)state->axis_dir[axis] * delta;
        state->pos_ms[axis] = clamp_axis_pos(state, axis, next);
    }
    if (finish) {
        state->axis_moving[axis] = false;
        state->axis_dir[axis] = 0;
        state->axis_move_dur_ms[axis] = 0;
    } else {
        state->axis_move_start_ms[axis] = now;
        if (state->axis_move_dur_ms[axis] > 0) {
            state->axis_move_dur_ms[axis] = (elapsed >= state->axis_move_dur_ms[axis])
                                                ? 0U
                                                : (state->axis_move_dur_ms[axis] - (unsigned)elapsed);
        }
    }
    return delta > 0 || finish;
}

static void integrate_domain(struct daemon_state *state, uint32_t domain, bool finish) {
    uint64_t now = now_ms();
    bool changed = false;
    for (unsigned axis = 0; axis < MOTORS_AXIS_COUNT; ++axis) {
        if ((domain & MOTORS_AXIS_BIT(axis)) && state->axis_moving[axis]) {
            if (integrate_axis(state, (enum motors_axis)axis, now, finish)) {
                changed = true;
            }
        }
    }
    if (changed) (void)pos_flush(state, false);
}

static long axis_avail_ms(const struct daemon_state *state, enum motors_axis axis, int dir) {
    long lo = 0, hi = 0;
    if (!axis_effective_bounds(state, axis, &lo, &hi)) {
        return -1; /* unbounded */
    }
    if (lo > hi) return 0; /* conflicting soft/hard layers */
    long long pos = (long long)state->pos_ms[axis];
    long long avail = (dir > 0) ? ((long long)hi - pos) : (pos - (long long)lo);
    if (avail <= 0) return 0;
    if (avail > (long long)LONG_MAX) return LONG_MAX;
    return (long)avail;
}

static int send_client_packet(struct client *client, const char *text) {
    if (!client || client->fd < 0 || !text) return -1;
    size_t length = strlen(text);
    for (int attempt = 0; attempt < 5; ++attempt) {
        ssize_t sent = send(client->fd, text, length, MSG_NOSIGNAL);
        if (sent >= 0) return 0;
        if (errno == EINTR) continue;
        if (errno == EAGAIN || errno == EWOULDBLOCK) {
            struct pollfd pfd = {.fd = client->fd, .events = POLLOUT};
            if (poll(&pfd, 1, 20) > 0) continue;
        }
        break;
    }
    return -1;
}

static void send_response(struct client *client, const char *id, bool ok,
                          const char *format, ...) {
    struct json_object *response = json_object_new_object();
    json_object_object_add(response, "version", json_object_new_int(1));
    json_object_object_add(response, "id", json_object_new_string(id ? id : ""));
    json_object_object_add(response, "ok", json_object_new_boolean(ok));
    json_object_object_add(response, "t_mono_ms", json_object_new_int64((int64_t)now_ms()));
    if (format && *format) {
        char detail[512];
        va_list arguments;
        va_start(arguments, format);
        vsnprintf(detail, sizeof(detail), format, arguments);
        va_end(arguments);
        json_object_object_add(response, ok ? "state" : "error",
                               json_object_new_string(detail));
    }
    const char *text = json_object_to_json_string_ext(response, JSON_C_TO_STRING_PLAIN);
    (void)send_client_packet(client, text);
    json_object_put(response);
}

static void send_driver_success(struct client *client, const char *id,
                                const char *state,
                                struct json_object *driver_reply) {
    struct json_object *response = json_object_new_object();
    struct json_object *completed = NULL;
    json_object_object_add(response, "version", json_object_new_int(1));
    json_object_object_add(response, "id", json_object_new_string(id));
    json_object_object_add(response, "ok", json_object_new_boolean(true));
    json_object_object_add(response, "state", json_object_new_string(state));
    json_object_object_add(response, "t_mono_ms",
                           json_object_new_int64((int64_t)now_ms()));
    if (json_object_object_get_ex(driver_reply, "completed_mono_ms", &completed))
        json_object_object_add(response, "driver_completed_mono_ms",
                               json_object_get(completed));
    const char *text = json_object_to_json_string_ext(response, JSON_C_TO_STRING_PLAIN);
    (void)send_client_packet(client, text);
    json_object_put(response);
}

static void forward_driver_reply(struct client *client, const char *id,
                                 struct json_object *driver_reply) {
    struct json_object *response = json_object_get(driver_reply);
    json_object_object_del(response, "id");
    json_object_object_add(response, "id", json_object_new_string(id));
    json_object_object_del(response, "version");
    json_object_object_add(response, "version", json_object_new_int(1));
    const char *text = json_object_to_json_string_ext(response,
                                                       JSON_C_TO_STRING_PLAIN);
    (void)send_client_packet(client, text);
    json_object_put(response);
}

static struct json_object *driver_request(struct daemon_state *state,
                                          struct json_object *request,
                                          char *error, size_t error_size) {
    const char *text = json_object_to_json_string_ext(request, JSON_C_TO_STRING_PLAIN);
    if (send(state->driver_fd, text, strlen(text), MSG_NOSIGNAL) < 0) {
        state->driver_ready = false;
        if (state->driver_pid > 0) kill(state->driver_pid, SIGKILL);
        snprintf(error, error_size, "driver send: %s", strerror(errno));
        return NULL;
    }
    char message[MESSAGE_MAX + 1];
    struct json_object *reply = NULL;
    for (;;) {
        ssize_t length = recv(state->driver_fd, message, MESSAGE_MAX, 0);
        if (length <= 0) {
            int saved_err = length < 0 ? errno : 0;
            state->driver_ready = false;
            if (saved_err == EAGAIN || saved_err == EWOULDBLOCK) {
                if (state->driver_pid > 0) kill(state->driver_pid, SIGKILL);
                snprintf(error, error_size, "driver timeout");
            } else {
                snprintf(error, error_size, "driver disconnected");
            }
            return NULL;
        }
        message[length] = '\0';
        reply = json_tokener_parse(message);
        struct json_object *event = NULL;
        if (reply && json_object_object_get_ex(reply, "event", &event)) {
            handle_driver_event(state, reply);
            json_object_put(reply);
            continue;
        }
        break;
    }
    struct json_object *ok = NULL;
    if (!reply || !json_object_object_get_ex(reply, "ok", &ok) ||
        !json_object_get_boolean(ok)) {
        struct json_object *detail = NULL;
        if (reply && json_object_object_get_ex(reply, "error", &detail))
            snprintf(error, error_size, "%s", json_object_get_string(detail));
        else
            snprintf(error, error_size, "invalid driver reply");
        if (reply) json_object_put(reply);
        return NULL;
    }
    return reply;
}

static struct json_object *new_driver_request(const char *operation) {
    char id[32];
    snprintf(id, sizeof(id), "driver-%u", ++driver_request_id);
    struct json_object *request = json_object_new_object();
    json_object_object_add(request, "version",
                           json_object_new_int(MOTORS_DRIVER_PROTOCOL_VERSION));
    json_object_object_add(request, "id", json_object_new_string(id));
    json_object_object_add(request, "op", json_object_new_string(operation));
    return request;
}

static uint32_t stop_domain(const struct daemon_state *state, enum motors_axis axis) {
    uint32_t domain = state->caps.stop_domain[axis];
    return domain ? domain : MOTORS_AXIS_BIT(axis);
}

static void clear_domain(struct daemon_state *state, uint32_t domain, bool clear_leases) {
    for (unsigned i = 0; i < CLIENT_MAX; ++i) {
        state->clients[i].active &= ~domain;
        if (clear_leases) state->clients[i].leases &= ~domain;
        for (unsigned axis = 0; axis < MOTORS_AXIS_COUNT; ++axis) {
            if (domain & MOTORS_AXIS_BIT(axis)) {
                if (clear_leases) {
                    state->clients[i].lease_deadline_ms[axis] = 0;
                    state->clients[i].lease_role[axis] = ROLE_NONE;
                }
            }
        }
    }
}

static void handle_driver_event(struct daemon_state *state,
                                struct json_object *event) {
    struct json_object *name = NULL;
    if (!json_object_object_get_ex(event, "event", &name) ||
        !json_object_is_type(name, json_type_string)) return;

    if (!strcmp(json_object_get_string(name), "telemetry")) {
        struct json_object *telemetry_name = NULL;
        struct json_object *value = NULL;
        if (!json_object_object_get_ex(event, "name", &telemetry_name) ||
            !json_object_is_type(telemetry_name, json_type_string) ||
            strcmp(json_object_get_string(telemetry_name), "zoom_magnification") ||
            !json_object_object_get_ex(event, "value", &value) ||
            (!json_object_is_type(value, json_type_double) &&
             !json_object_is_type(value, json_type_int))) return;
        double parsed = json_object_get_double(value);
        if (parsed < 1.0 || parsed > 1000.0) return;
        state->zoom_magnification = parsed;
        state->zoom_observed_mono_ms = now_ms();

        struct json_object *message = json_object_new_object();
        json_object_object_add(message, "version", json_object_new_int(1));
        json_object_object_add(message, "event", json_object_new_string("telemetry"));
        json_object_object_add(message, "name",
                               json_object_new_string("zoom_magnification"));
        json_object_object_add(message, "value", json_object_new_double(parsed));
        struct json_object *observed = NULL;
        if (json_object_object_get_ex(event, "observed_mono_ms", &observed) &&
            json_object_is_type(observed, json_type_int))
            json_object_object_add(message, "driver_observed_mono_ms",
                                   json_object_get(observed));
        const char *text = json_object_to_json_string_ext(
            message, JSON_C_TO_STRING_PLAIN);
        for (unsigned i = 0; i < CLIENT_MAX; ++i) {
            struct client *client = &state->clients[i];
            if (client->fd >= 0 && client->subscribed)
                (void)send(client->fd, text, strlen(text),
                           MSG_NOSIGNAL | MSG_DONTWAIT);
        }
        json_object_put(message);
        return;
    }

    struct json_object *axes = NULL;
    if (!json_object_object_get_ex(event, "axes", &axes) ||
        !json_object_is_type(axes, json_type_int)) return;
    uint32_t domain = (uint32_t)json_object_get_int64(axes);
    integrate_domain(state, domain, true);
    clear_domain(state, domain, false);

    struct json_object *message = json_object_new_object();
    json_object_object_add(message, "version", json_object_new_int(1));
    json_object_object_add(message, "event", json_object_get(name));
    json_object_object_add(message, "axes", json_object_new_int64(domain));
    struct json_object *completed = NULL;
    if (json_object_object_get_ex(event, "completed_mono_ms", &completed))
        json_object_object_add(message, "driver_completed_mono_ms",
                               json_object_get(completed));
    const char *text = json_object_to_json_string_ext(message, JSON_C_TO_STRING_PLAIN);
    for (unsigned i = 0; i < CLIENT_MAX; ++i) {
        struct client *client = &state->clients[i];
        if (client->fd >= 0 && client->subscribed)
            (void)send(client->fd, text, strlen(text), MSG_NOSIGNAL | MSG_DONTWAIT);
    }
    json_object_put(message);
}

static void receive_driver_event(struct daemon_state *state) {
    char message[MESSAGE_MAX + 1];
    ssize_t length = recv(state->driver_fd, message, MESSAGE_MAX, MSG_DONTWAIT);
    if (length <= 0) return;
    message[length] = '\0';
    struct json_object *event = json_tokener_parse(message);
    if (event) {
        handle_driver_event(state, event);
        json_object_put(event);
    }
}

static void send_movement_ended(struct daemon_state *state, uint32_t domain,
                                struct json_object *driver_reply) {
    struct json_object *message = json_object_new_object();
    json_object_object_add(message, "version", json_object_new_int(1));
    json_object_object_add(message, "event",
                           json_object_new_string("movement_ended"));
    json_object_object_add(message, "axes", json_object_new_int64(domain));
    struct json_object *completed = NULL;
    if (json_object_object_get_ex(driver_reply, "completed_mono_ms", &completed))
        json_object_object_add(message, "driver_completed_mono_ms",
                               json_object_get(completed));
    const char *text = json_object_to_json_string_ext(message,
                                                       JSON_C_TO_STRING_PLAIN);
    for (unsigned i = 0; i < CLIENT_MAX; ++i) {
        struct client *client = &state->clients[i];
        if (client->fd >= 0 && client->subscribed)
            (void)send(client->fd, text, strlen(text),
                       MSG_NOSIGNAL | MSG_DONTWAIT);
    }
    json_object_put(message);
}

static int driver_stop(struct daemon_state *state, uint32_t domain,
                       char *error, size_t error_size, bool clear_leases) {
    struct json_object *request = new_driver_request("stop");
    json_object_object_add(request, "axes", json_object_new_int64(domain));
    struct json_object *reply = driver_request(state, request, error, error_size);
    json_object_put(request);
    if (!reply) return -1;
    if (!clear_leases) send_movement_ended(state, domain, reply);
    json_object_put(reply);
    integrate_domain(state, domain, true);
    clear_domain(state, domain, clear_leases);
    return 0;
}

static enum client_role domain_owner_role(const struct client *owner,
                                          uint32_t domain) {
    enum client_role max_role = ROLE_NONE;
    for (unsigned i = 0; i < MOTORS_AXIS_COUNT; ++i) {
        uint32_t bit = MOTORS_AXIS_BIT(i);
        if ((owner->leases & domain & bit) && owner->lease_role[i] > max_role)
            max_role = owner->lease_role[i];
    }
    return max_role;
}

static void send_lease_revoked(struct client *client, uint32_t domain,
                               const char *reason) {
    struct json_object *event = json_object_new_object();
    json_object_object_add(event, "version", json_object_new_int(1));
    json_object_object_add(event, "event", json_object_new_string("lease_revoked"));
    json_object_object_add(event, "axes", json_object_new_int64(domain));
    json_object_object_add(event, "reason", json_object_new_string(reason));
    json_object_object_add(event, "t_mono_ms",
                           json_object_new_int64((int64_t)now_ms()));
    const char *text = json_object_to_json_string_ext(event, JSON_C_TO_STRING_PLAIN);
    (void)send(client->fd, text, strlen(text), MSG_NOSIGNAL | MSG_DONTWAIT);
    json_object_put(event);
}

static void handle_capabilities(struct daemon_state *state, struct client *client,
                                const char *id) {
    struct json_object *response = json_object_new_object();
    struct json_object *axes = json_object_new_array();
    for (unsigned axis = 0; axis < MOTORS_AXIS_COUNT; ++axis) {
        if (state->caps.axes & MOTORS_AXIS_BIT(axis))
            json_object_array_add(axes, json_object_new_string(axis_name((enum motors_axis)axis)));
    }
    json_object_object_add(response, "version", json_object_new_int(1));
    json_object_object_add(response, "id", json_object_new_string(id));
    json_object_object_add(response, "ok", json_object_new_boolean(true));
    json_object_object_add(response, "driver", json_object_new_string(state->caps.name));
    json_object_object_add(response, "axes", axes);
    json_object_object_add(response, "raw", json_object_new_boolean(state->caps.supports_raw));
    json_object_object_add(response, "available", json_object_new_boolean(state->driver_ready));
    const char *text = json_object_to_json_string_ext(response, JSON_C_TO_STRING_PLAIN);
    (void)send_client_packet(client, text);
    json_object_put(response);
}

static void handle_status(struct daemon_state *state, struct client *client,
                          const char *id) {
    integrate_domain(state, (1U << MOTORS_AXIS_COUNT) - 1U, false);
    struct json_object *response = json_object_new_object();
    json_object_object_add(response, "version", json_object_new_int(1));
    json_object_object_add(response, "id", json_object_new_string(id));
    json_object_object_add(response, "ok", json_object_new_boolean(true));
    json_object_object_add(response, "driver", json_object_new_string(state->caps.name));
    json_object_object_add(response, "available", json_object_new_boolean(state->driver_ready));
    if (state->zoom_magnification >= 1.0) {
        json_object_object_add(response, "zoom_magnification",
                               json_object_new_double(state->zoom_magnification));
        json_object_object_add(response, "zoom_mag_x10",
                               json_object_new_int((int)(state->zoom_magnification * 10.0 + 0.5)));
    }
    json_object_object_add(response, "pan_ms",
                           json_object_new_int64(state->pos_ms[MOTORS_AXIS_PAN]));
    json_object_object_add(response, "tilt_ms",
                           json_object_new_int64(state->pos_ms[MOTORS_AXIS_TILT]));
    json_object_object_add(response, "focus_ms",
                           json_object_new_int64(state->pos_ms[MOTORS_AXIS_FOCUS]));
    uint32_t moving_axes = 0;
    for (unsigned a = 0; a < MOTORS_AXIS_COUNT; ++a) {
        if (state->axis_moving[a]) moving_axes |= MOTORS_AXIS_BIT(a);
    }
    json_object_object_add(response, "moving_axes", json_object_new_int64(moving_axes));
    json_object_object_add(response, "pos_trusted", json_object_new_boolean(state->pos_trusted));

    struct json_object *limits = json_object_new_object();
    json_object_object_add(limits, "pan_enabled",
                           json_object_new_boolean(state->limit_enabled[MOTORS_AXIS_PAN]));
    json_object_object_add(limits, "pan_min_ms",
                           json_object_new_int64(state->limit_min_ms[MOTORS_AXIS_PAN]));
    json_object_object_add(limits, "pan_max_ms",
                           json_object_new_int64(state->limit_max_ms[MOTORS_AXIS_PAN]));
    json_object_object_add(limits, "tilt_enabled",
                           json_object_new_boolean(state->limit_enabled[MOTORS_AXIS_TILT]));
    json_object_object_add(limits, "tilt_min_ms",
                           json_object_new_int64(state->limit_min_ms[MOTORS_AXIS_TILT]));
    json_object_object_add(limits, "tilt_max_ms",
                           json_object_new_int64(state->limit_max_ms[MOTORS_AXIS_TILT]));
    json_object_object_add(limits, "hard_pan_enabled",
                           json_object_new_boolean(state->hard_limit_enabled[MOTORS_AXIS_PAN]));
    json_object_object_add(limits, "hard_pan_min_ms",
                           json_object_new_int64(state->hard_limit_min_ms[MOTORS_AXIS_PAN]));
    json_object_object_add(limits, "hard_pan_max_ms",
                           json_object_new_int64(state->hard_limit_max_ms[MOTORS_AXIS_PAN]));
    json_object_object_add(limits, "hard_tilt_enabled",
                           json_object_new_boolean(state->hard_limit_enabled[MOTORS_AXIS_TILT]));
    json_object_object_add(limits, "hard_tilt_min_ms",
                           json_object_new_int64(state->hard_limit_min_ms[MOTORS_AXIS_TILT]));
    json_object_object_add(limits, "hard_tilt_max_ms",
                           json_object_new_int64(state->hard_limit_max_ms[MOTORS_AXIS_TILT]));
    json_object_object_add(response, "limits", limits);

    const char *text = json_object_to_json_string_ext(response, JSON_C_TO_STRING_PLAIN);
    (void)send_client_packet(client, text);
    json_object_put(response);
}

static bool role_authorized(int client_fd, enum client_role role) {
    if (role != ROLE_SAFETY) return true;
    struct ucred cred;
    socklen_t len = sizeof(cred);
    if (getsockopt(client_fd, SOL_SOCKET, SO_PEERCRED, &cred, &len) != 0)
        return false;
    return cred.uid == 0 || cred.uid == geteuid();
}

static void handle_acquire(struct daemon_state *state, struct client *client,
                           struct json_object *request, const char *id) {
    enum motors_axis axis;
    const char *axis_text = json_string(request, "axis");
    enum client_role role = parse_role(json_string(request, "role"));
    if (parse_axis(axis_text, &axis) != 0 || role == ROLE_NONE ||
        !(state->caps.axes & MOTORS_AXIS_BIT(axis))) {
        send_response(client, id, false, "invalid acquire request");
        return;
    }
    if (!role_authorized(client->fd, role)) {
        send_response(client, id, false, "unauthorized role");
        return;
    }
    unsigned lease_ms;
    if (json_uint(request, "lease_ms", &lease_ms) != 0 || lease_ms == 0) {
        send_response(client, id, false, "positive lease_ms required");
        return;
    }
    uint32_t domain = stop_domain(state, axis);
    enum client_role highest_owner_role = ROLE_NONE;
    bool has_other_owner = false;
    for (unsigned i = 0; i < CLIENT_MAX; ++i) {
        struct client *candidate = &state->clients[i];
        if (candidate != client && candidate->fd >= 0 && (candidate->leases & domain)) {
            has_other_owner = true;
            enum client_role cand_role = domain_owner_role(candidate, domain);
            if (cand_role > highest_owner_role)
                highest_owner_role = cand_role;
        }
    }
    bool preempted = false;
    if (has_other_owner) {
        if (role <= highest_owner_role) {
            send_response(client, id, false, "busy:%s", role_name(highest_owner_role));
            return;
        }
        uint32_t revoked_by_client[CLIENT_MAX] = {0};
        for (unsigned i = 0; i < CLIENT_MAX; ++i) {
            struct client *candidate = &state->clients[i];
            if (candidate != client && candidate->fd >= 0)
                revoked_by_client[i] = candidate->leases & domain;
        }
        char error[160] = "";
        if (driver_stop(state, domain, error, sizeof(error), true) != 0) {
            send_response(client, id, false, "preempt stop failed:%s", error);
            return;
        }
        for (unsigned i = 0; i < CLIENT_MAX; ++i) {
            struct client *candidate = &state->clients[i];
            if (revoked_by_client[i] && candidate->subscribed)
                send_lease_revoked(candidate, revoked_by_client[i], "preempted");
        }
        preempted = true;
    }
    client->leases |= domain;
    uint64_t deadline = now_ms() + lease_ms;
    for (unsigned i = 0; i < MOTORS_AXIS_COUNT; ++i) {
        if (domain & MOTORS_AXIS_BIT(i)) {
            client->lease_role[i] = role;
            client->lease_deadline_ms[i] = deadline;
        }
    }
    send_response(client, id, true, preempted ? "acquired:preempted" : "acquired");
}

static void handle_move(struct daemon_state *state, struct client *client,
                        struct json_object *request, const char *id) {
    const char *axis_text = json_string(request, "axis");
    const char *direction = json_string(request, "direction");
    if (!axis_text || !*axis_text || !direction || !*direction) {
        send_response(client, id, false, "invalid move request");
        return;
    }
    bool is_pantilt = !strcmp(axis_text, "pantilt");
    enum motors_axis axis = MOTORS_AXIS_PAN;
    const char *pan_dir = NULL;
    const char *tilt_dir = NULL;
    uint32_t bit = 0;
    if (is_pantilt) {
        if (!strcmp(direction, "upleft")) { tilt_dir = "up"; pan_dir = "left"; }
        else if (!strcmp(direction, "upright")) { tilt_dir = "up"; pan_dir = "right"; }
        else if (!strcmp(direction, "downleft")) { tilt_dir = "down"; pan_dir = "left"; }
        else if (!strcmp(direction, "downright")) { tilt_dir = "down"; pan_dir = "right"; }
        else {
            send_response(client, id, false, "invalid pantilt direction");
            return;
        }
        bit = MOTORS_AXIS_BIT(MOTORS_AXIS_PAN) | MOTORS_AXIS_BIT(MOTORS_AXIS_TILT);
        if ((client->leases & bit) != bit) {
            send_response(client, id, false, "lease required");
            return;
        }
    } else {
        if (parse_axis(axis_text, &axis) != 0) {
            send_response(client, id, false, "invalid move request");
            return;
        }
        bit = MOTORS_AXIS_BIT(axis);
        if (!(client->leases & bit)) {
            send_response(client, id, false, "lease required");
            return;
        }
    }
    unsigned duration_ms = 0;
    struct json_object *duration = NULL;
    if (json_object_object_get_ex(request, "duration_ms", &duration) &&
        json_uint(request, "duration_ms", &duration_ms) != 0) {
        send_response(client, id, false, "invalid duration_ms");
        return;
    }
    unsigned speed = 0;
    struct json_object *speed_obj = NULL;
    if (json_object_object_get_ex(request, "speed", &speed_obj) &&
        (json_uint(request, "speed", &speed) != 0 || speed > 255)) {
        send_response(client, id, false, "invalid speed");
        return;
    }

    /* Integrate elapsed progress without finishing so rejected moves don't drop tracking. */
    integrate_domain(state, bit, false);
    int pdir = 0, tdir = 0, sdir = 0;
    if (is_pantilt) {
        double pscale = axis_speed_scale(state, MOTORS_AXIS_PAN, speed);
        double tscale = axis_speed_scale(state, MOTORS_AXIS_TILT, speed);
        pdir = direction_sign(MOTORS_AXIS_PAN, pan_dir);
        tdir = direction_sign(MOTORS_AXIS_TILT, tilt_dir);
        long ap = axis_avail_ms(state, MOTORS_AXIS_PAN, pdir);
        long at = axis_avail_ms(state, MOTORS_AXIS_TILT, tdir);
        if (ap == 0 && at == 0) {
            send_response(client, id, false, "soft limit reached");
            return;
        }
        if (ap == 0) {
            is_pantilt = false;
            axis = MOTORS_AXIS_TILT;
            direction = tilt_dir;
            sdir = tdir;
            bit = MOTORS_AXIS_BIT(MOTORS_AXIS_TILT);
            if (at > 0) {
                unsigned aw = (unsigned)((double)at / tscale + 0.5);
                if (aw < 1U) aw = 1U;
                if (duration_ms == 0 || duration_ms > aw) duration_ms = aw;
            }
        } else if (at == 0) {
            is_pantilt = false;
            axis = MOTORS_AXIS_PAN;
            direction = pan_dir;
            sdir = pdir;
            bit = MOTORS_AXIS_BIT(MOTORS_AXIS_PAN);
            if (ap > 0) {
                unsigned aw = (unsigned)((double)ap / pscale + 0.5);
                if (aw < 1U) aw = 1U;
                if (duration_ms == 0 || duration_ms > aw) duration_ms = aw;
            }
        } else {
            if (ap > 0) {
                unsigned awp = (unsigned)((double)ap / pscale + 0.5);
                if (awp < 1U) awp = 1U;
                if (duration_ms == 0 || duration_ms > awp) duration_ms = awp;
            }
            if (at > 0) {
                unsigned awt = (unsigned)((double)at / tscale + 0.5);
                if (awt < 1U) awt = 1U;
                if (duration_ms == 0 || duration_ms > awt) duration_ms = awt;
            }
        }
    } else {
        double sscale = axis_speed_scale(state, axis, speed);
        sdir = direction_sign(axis, direction);
        if (sdir != 0) {
            long av = axis_avail_ms(state, axis, sdir);
            if (av == 0) {
                send_response(client, id, false, "soft limit reached");
                return;
            }
            if (av > 0) {
                unsigned aw = (unsigned)((double)av / sscale + 0.5);
                if (aw < 1U) aw = 1U;
                if (duration_ms == 0 || duration_ms > aw) duration_ms = aw;
            }
        }
    }

    char error[160] = "";
    struct json_object *driver_message = new_driver_request(is_pantilt ? "move_pt" : "move");
    if (is_pantilt) {
        json_object_object_add(driver_message, "pan_direction", json_object_new_string(pan_dir));
        json_object_object_add(driver_message, "tilt_direction", json_object_new_string(tilt_dir));
    } else {
        json_object_object_add(driver_message, "axis", json_object_new_int(axis));
        json_object_object_add(driver_message, "direction", json_object_new_string(direction));
    }
    if (speed > 0)
        json_object_object_add(driver_message, "speed", json_object_new_int64(speed));
    json_object_object_add(driver_message, "duration_ms", json_object_new_int64(duration_ms));
    struct json_object *driver_reply = driver_request(state, driver_message,
                                                       error, sizeof(error));
    json_object_put(driver_message);
    if (!driver_reply) {
        send_response(client, id, false, "%s", error[0] ? error : "driver move failed");
        return;
    }
    uint32_t finish_bit = bit;
    if (is_pantilt || axis == MOTORS_AXIS_PAN || axis == MOTORS_AXIS_TILT) {
        finish_bit |= MOTORS_AXIS_BIT(MOTORS_AXIS_PAN) | MOTORS_AXIS_BIT(MOTORS_AXIS_TILT);
    }
    integrate_domain(state, finish_bit, true);
    uint64_t t_start = now_ms();
    if (is_pantilt) {
        state->axis_moving[MOTORS_AXIS_PAN] = true;
        state->axis_dir[MOTORS_AXIS_PAN] = pdir;
        state->axis_move_start_ms[MOTORS_AXIS_PAN] = t_start;
        state->axis_move_dur_ms[MOTORS_AXIS_PAN] = duration_ms;
        state->axis_move_speed[MOTORS_AXIS_PAN] = speed;
        state->axis_moving[MOTORS_AXIS_TILT] = true;
        state->axis_dir[MOTORS_AXIS_TILT] = tdir;
        state->axis_move_start_ms[MOTORS_AXIS_TILT] = t_start;
        state->axis_move_dur_ms[MOTORS_AXIS_TILT] = duration_ms;
        state->axis_move_speed[MOTORS_AXIS_TILT] = speed;
    } else if (sdir != 0) {
        state->axis_moving[axis] = true;
        state->axis_dir[axis] = sdir;
        state->axis_move_start_ms[axis] = t_start;
        state->axis_move_dur_ms[axis] = duration_ms;
        state->axis_move_speed[axis] = speed;
    }
    client->active |= bit;
    send_driver_success(client, id, "start_sent", driver_reply);
    json_object_put(driver_reply);
}

static void handle_stop(struct daemon_state *state, struct client *client,
                        struct json_object *request, const char *id) {
    const char *axis_text = json_string(request, "axis");
    uint32_t domain = state->caps.axes;
    if (axis_text && strcmp(axis_text, "all")) {
        enum motors_axis axis;
        if (parse_axis(axis_text, &axis) != 0) {
            send_response(client, id, false, "invalid stop axis");
            return;
        }
        domain = stop_domain(state, axis);
    }
    char error[160] = "";
    if (driver_stop(state, domain, error, sizeof(error), false) != 0) {
        send_response(client, id, false, "%s", error[0] ? error : "driver stop failed");
        return;
    }
    send_response(client, id, true, "stop_sent");
}

static void handle_raw(struct daemon_state *state, struct client *client,
                       struct json_object *request, const char *id) {
    if (!state->caps.supports_raw) {
        send_response(client, id, false, "raw unsupported");
        return;
    }
    for (unsigned i = 0; i < CLIENT_MAX; ++i) {
        if (&state->clients[i] != client && state->clients[i].fd >= 0 &&
            state->clients[i].leases) {
            send_response(client, id, false, "driver owned by another client");
            return;
        }
    }
    struct json_object *payload = NULL;
    if (!json_object_object_get_ex(request, "payload", &payload)) {
        send_response(client, id, false, "raw payload required");
        return;
    }
    char error[160] = "";
    struct json_object *driver_message = new_driver_request("raw");
    json_object_object_add(driver_message, "payload", json_object_get(payload));
    struct json_object *driver_reply = driver_request(state, driver_message,
                                                       error, sizeof(error));
    json_object_put(driver_message);
    if (!driver_reply) {
        send_response(client, id, false, "%s", error[0] ? error : "driver raw failed");
        return;
    }
    state->pos_trusted = false;
    send_driver_success(client, id, "raw_sent", driver_reply);
    json_object_put(driver_reply);
}

static void handle_describe(struct daemon_state *state, struct client *client,
                            const char *id) {
    char error[160] = "";
    struct json_object *driver_message = new_driver_request("describe");
    struct json_object *driver_reply = driver_request(state, driver_message,
                                                       error, sizeof(error));
    json_object_put(driver_message);
    if (!driver_reply) {
        send_response(client, id, false, "%s",
                      error[0] ? error : "driver description failed");
        return;
    }
    forward_driver_reply(client, id, driver_reply);
    json_object_put(driver_reply);
}

static void handle_command(struct daemon_state *state, struct client *client,
                           struct json_object *request, const char *id) {
    const char *name = json_string(request, "name");
    if (!name || !*name) {
        send_response(client, id, false, "command name required");
        return;
    }
    for (unsigned i = 0; i < CLIENT_MAX; ++i) {
        if (&state->clients[i] != client && state->clients[i].fd >= 0 &&
            state->clients[i].leases) {
            send_response(client, id, false, "motor busy");
            return;
        }
    }
    struct json_object *driver_message = new_driver_request("command");
    json_object_object_add(driver_message, "name", json_object_new_string(name));
    struct json_object *value = NULL;
    if (json_object_object_get_ex(request, "value", &value))
        json_object_object_add(driver_message, "value", json_object_get(value));
    char error[160] = "";
    struct json_object *driver_reply = driver_request(state, driver_message,
                                                       error, sizeof(error));
    json_object_put(driver_message);
    if (!driver_reply) {
        send_response(client, id, false, "%s",
                      error[0] ? error : "driver command failed");
        return;
    }
    state->pos_trusted = false;
    send_driver_success(client, id, "command_sent", driver_reply);
    json_object_put(driver_reply);
}

static void handle_set_position(struct daemon_state *state, struct client *client,
                                struct json_object *request, const char *id) {
    if (!role_authorized(client->fd, ROLE_SAFETY)) {
        send_response(client, id, false, "unauthorized role");
        return;
    }
    integrate_domain(state, (1U << MOTORS_AXIS_COUNT) - 1U, false);
    long pv = 0, tv = 0, fv = 0;
    bool hp = false, ht = false, hf = false, persist = false;
    if (json_long_opt(request, "pan_ms", &pv, &hp) != 0 ||
        json_long_opt(request, "tilt_ms", &tv, &ht) != 0 ||
        json_long_opt(request, "focus_ms", &fv, &hf) != 0) {
        send_response(client, id, false, "invalid position");
        return;
    }
    (void)json_bool_val(request, "persist", &persist);
    uint64_t now = now_ms();
    if (hp) {
        state->pos_ms[MOTORS_AXIS_PAN] = pv;
        if (state->axis_moving[MOTORS_AXIS_PAN]) state->axis_move_start_ms[MOTORS_AXIS_PAN] = now;
    }
    if (ht) {
        state->pos_ms[MOTORS_AXIS_TILT] = tv;
        if (state->axis_moving[MOTORS_AXIS_TILT]) state->axis_move_start_ms[MOTORS_AXIS_TILT] = now;
    }
    if (hf) {
        state->pos_ms[MOTORS_AXIS_FOCUS] = fv;
        if (state->axis_moving[MOTORS_AXIS_FOCUS]) state->axis_move_start_ms[MOTORS_AXIS_FOCUS] = now;
    }
    state->pos_trusted = true;
    if (!pos_flush(state, persist)) {
        send_response(client, id, false, "failed to persist position");
        return;
    }
    handle_status(state, client, id);
}

static void handle_persist_position(struct daemon_state *state, struct client *client,
                                    const char *id) {
    if (!role_authorized(client->fd, ROLE_SAFETY)) {
        send_response(client, id, false, "unauthorized role");
        return;
    }
    integrate_domain(state, (1U << MOTORS_AXIS_COUNT) - 1U, false);
    if (!pos_flush(state, true)) {
        send_response(client, id, false, "failed to persist position");
        return;
    }
    handle_status(state, client, id);
}

static void handle_set_limits(struct daemon_state *state, struct client *client,
                              struct json_object *request, const char *id) {
    if (!role_authorized(client->fd, ROLE_SAFETY)) {
        send_response(client, id, false, "unauthorized role");
        return;
    }
    bool pan_en = state->limit_enabled[MOTORS_AXIS_PAN];
    long pan_min = state->limit_min_ms[MOTORS_AXIS_PAN];
    long pan_max = state->limit_max_ms[MOTORS_AXIS_PAN];
    bool tilt_en = state->limit_enabled[MOTORS_AXIS_TILT];
    long tilt_min = state->limit_min_ms[MOTORS_AXIS_TILT];
    long tilt_max = state->limit_max_ms[MOTORS_AXIS_TILT];

    bool hard_pan_en = state->hard_limit_enabled[MOTORS_AXIS_PAN];
    long hard_pan_min = state->hard_limit_min_ms[MOTORS_AXIS_PAN];
    long hard_pan_max = state->hard_limit_max_ms[MOTORS_AXIS_PAN];
    bool hard_tilt_en = state->hard_limit_enabled[MOTORS_AXIS_TILT];
    long hard_tilt_min = state->hard_limit_min_ms[MOTORS_AXIS_TILT];
    long hard_tilt_max = state->hard_limit_max_ms[MOTORS_AXIS_TILT];

    bool p1 = false, p2 = false, t1 = false, t2 = false;
    bool hp1 = false, hp2 = false, ht1 = false, ht2 = false;
    (void)json_bool_val(request, "pan_enabled", &pan_en);
    (void)json_bool_val(request, "tilt_enabled", &tilt_en);
    (void)json_bool_val(request, "hard_pan_enabled", &hard_pan_en);
    (void)json_bool_val(request, "hard_tilt_enabled", &hard_tilt_en);
    if (json_long_opt(request, "pan_min_ms", &pan_min, &p1) != 0 ||
        json_long_opt(request, "pan_max_ms", &pan_max, &p2) != 0 ||
        json_long_opt(request, "tilt_min_ms", &tilt_min, &t1) != 0 ||
        json_long_opt(request, "tilt_max_ms", &tilt_max, &t2) != 0 ||
        json_long_opt(request, "hard_pan_min_ms", &hard_pan_min, &hp1) != 0 ||
        json_long_opt(request, "hard_pan_max_ms", &hard_pan_max, &hp2) != 0 ||
        json_long_opt(request, "hard_tilt_min_ms", &hard_tilt_min, &ht1) != 0 ||
        json_long_opt(request, "hard_tilt_max_ms", &hard_tilt_max, &ht2) != 0) {
        send_response(client, id, false, "invalid limits: value out of range");
        return;
    }

    if ((pan_en && pan_min > pan_max) || (tilt_en && tilt_min > tilt_max) ||
        (hard_pan_en && hard_pan_min > hard_pan_max) ||
        (hard_tilt_en && hard_tilt_min > hard_tilt_max)) {
        send_response(client, id, false, "invalid limits: min_ms > max_ms");
        return;
    }

    bool old_en[MOTORS_AXIS_COUNT];
    long old_min[MOTORS_AXIS_COUNT], old_max[MOTORS_AXIS_COUNT];
    bool old_hen[MOTORS_AXIS_COUNT];
    long old_hmin[MOTORS_AXIS_COUNT], old_hmax[MOTORS_AXIS_COUNT];
    memcpy(old_en, state->limit_enabled, sizeof(old_en));
    memcpy(old_min, state->limit_min_ms, sizeof(old_min));
    memcpy(old_max, state->limit_max_ms, sizeof(old_max));
    memcpy(old_hen, state->hard_limit_enabled, sizeof(old_hen));
    memcpy(old_hmin, state->hard_limit_min_ms, sizeof(old_hmin));
    memcpy(old_hmax, state->hard_limit_max_ms, sizeof(old_hmax));

    state->limit_enabled[MOTORS_AXIS_PAN] = pan_en;
    state->limit_min_ms[MOTORS_AXIS_PAN] = pan_min;
    state->limit_max_ms[MOTORS_AXIS_PAN] = pan_max;
    state->limit_enabled[MOTORS_AXIS_TILT] = tilt_en;
    state->limit_min_ms[MOTORS_AXIS_TILT] = tilt_min;
    state->limit_max_ms[MOTORS_AXIS_TILT] = tilt_max;
    state->hard_limit_enabled[MOTORS_AXIS_PAN] = hard_pan_en;
    state->hard_limit_min_ms[MOTORS_AXIS_PAN] = hard_pan_min;
    state->hard_limit_max_ms[MOTORS_AXIS_PAN] = hard_pan_max;
    state->hard_limit_enabled[MOTORS_AXIS_TILT] = hard_tilt_en;
    state->hard_limit_min_ms[MOTORS_AXIS_TILT] = hard_tilt_min;
    state->hard_limit_max_ms[MOTORS_AXIS_TILT] = hard_tilt_max;

    if (limits_save(state) != 0) {
        memcpy(state->limit_enabled, old_en, sizeof(old_en));
        memcpy(state->limit_min_ms, old_min, sizeof(old_min));
        memcpy(state->limit_max_ms, old_max, sizeof(old_max));
        memcpy(state->hard_limit_enabled, old_hen, sizeof(old_hen));
        memcpy(state->hard_limit_min_ms, old_hmin, sizeof(old_hmin));
        memcpy(state->hard_limit_max_ms, old_hmax, sizeof(old_hmax));
        send_response(client, id, false, "failed to save limits");
        return;
    }
    handle_status(state, client, id);
}

static void handle_request(struct daemon_state *state, struct client *client,
                           const char *message) {
    struct json_object *request = json_tokener_parse(message);
    if (!request || !json_object_is_type(request, json_type_object)) {
        send_response(client, "", false, "invalid JSON");
        if (request) json_object_put(request);
        return;
    }
    const char *id = json_string(request, "id");
    const char *operation = json_string(request, "op");
    unsigned version = 0;
    (void)json_uint(request, "version", &version);
    if (!id || !*id || !operation || version != 1) {
        send_response(client, id, false, version == 1 ? "invalid request" : "unsupported version");
    } else if (!strcmp(operation, "capabilities")) {
        handle_capabilities(state, client, id);
    } else if (!strcmp(operation, "status")) {
        handle_status(state, client, id);
    } else if (!strcmp(operation, "set_position")) {
        handle_set_position(state, client, request, id);
    } else if (!strcmp(operation, "persist_position")) {
        handle_persist_position(state, client, id);
    } else if (!strcmp(operation, "set_limits")) {
        handle_set_limits(state, client, request, id);
    } else if (!state->driver_ready) {
        send_response(client, id, false, "driver unavailable");
    } else if (!strcmp(operation, "acquire")) {
        handle_acquire(state, client, request, id);
    } else if (!strcmp(operation, "move")) {
        handle_move(state, client, request, id);
    } else if (!strcmp(operation, "stop")) {
        handle_stop(state, client, request, id);
    } else if (!strcmp(operation, "raw")) {
        handle_raw(state, client, request, id);
    } else if (!strcmp(operation, "describe")) {
        handle_describe(state, client, id);
    } else if (!strcmp(operation, "command")) {
        handle_command(state, client, request, id);
    } else if (!strcmp(operation, "subscribe")) {
        client->subscribed = true;
        send_response(client, id, true, "subscribed");
    } else if (!strcmp(operation, "release")) {
        uint32_t domain = client->leases;
        char error[160] = "";
        if (domain && driver_stop(state, domain, error, sizeof(error), true) != 0)
            send_response(client, id, false, "%s", error);
        else
            send_response(client, id, true, "released");
    } else {
        send_response(client, id, false, "unsupported operation");
    }
    json_object_put(request);
}

static void close_client(struct daemon_state *state, struct client *client) {
    if (client->fd < 0) return;
    uint32_t active_domains = 0;
    for (unsigned axis = 0; axis < MOTORS_AXIS_COUNT; ++axis) {
        if (client->active & MOTORS_AXIS_BIT(axis))
            active_domains |= stop_domain(state, (enum motors_axis)axis);
    }
    if (active_domains) {
        char error[160] = "";
        (void)driver_stop(state, active_domains, error, sizeof(error), true);
    }
    close(client->fd);
    memset(client, 0, sizeof(*client));
    client->fd = -1;
}

static void process_deadlines(struct daemon_state *state) {
    uint64_t now = now_ms();
    if (now >= state->last_ram_flush_ms + 100U) {
        bool any_moving = false;
        for (unsigned a = 0; a < MOTORS_AXIS_COUNT; ++a) {
            if (state->axis_moving[a]) {
                any_moving = true;
                break;
            }
        }
        if (any_moving) {
            integrate_domain(state, (1U << MOTORS_AXIS_COUNT) - 1U, false);
        }
        state->last_ram_flush_ms = now;
    }
    if (!state->driver_ready && state->next_recovery_ms &&
        now >= state->next_recovery_ms) {
        if (start_driver(state, state->driver_path,
                         state->driver_configuration) == 0) {
            state->next_recovery_ms = 0;
            fprintf(stderr, "motor driver recovered after retry\n");
        } else {
            reap_driver(state);
            state->next_recovery_ms = now_ms() + 1000;
        }
    }
    for (unsigned client_index = 0; client_index < CLIENT_MAX; ++client_index) {
        struct client *client = &state->clients[client_index];
        if (client->fd < 0) continue;
        for (unsigned axis = 0; axis < MOTORS_AXIS_COUNT; ++axis) {
            uint32_t bit = MOTORS_AXIS_BIT(axis);
            bool lease_expired = (client->leases & bit) && client->lease_deadline_ms[axis] &&
                                 now >= client->lease_deadline_ms[axis];
            if (!lease_expired) continue;
            char error[160] = "";
            uint32_t domain = stop_domain(state, (enum motors_axis)axis);
            if (driver_stop(state, domain, error, sizeof(error), true) == 0 &&
                client->subscribed)
                send_lease_revoked(client, domain, "expired");
        }
    }
}

static int start_driver(struct daemon_state *state, const char *path,
                        const char *configuration) {
    int sockets[2];
    if (socketpair(AF_UNIX, SOCK_SEQPACKET | SOCK_CLOEXEC, 0, sockets) != 0) return -1;
    pid_t pid = fork();
    if (pid < 0) {
        close(sockets[0]);
        close(sockets[1]);
        return -1;
    }
    if (pid == 0) {
        close(sockets[0]);
        (void)fcntl(sockets[1], F_SETFD, 0);
        char fd_text[24];
        snprintf(fd_text, sizeof(fd_text), "%d", sockets[1]);
        execl(path, path, "--fd", fd_text, "--config", configuration, (char *)NULL);
        fprintf(stderr, "exec driver %s: %s\n", path, strerror(errno));
        _exit(127);
    }
    close(sockets[1]);
    state->driver_fd = sockets[0];
    state->driver_pid = pid;
    struct timeval timeout = {.tv_sec = 15, .tv_usec = 0};
    (void)setsockopt(state->driver_fd, SOL_SOCKET, SO_RCVTIMEO,
                     &timeout, sizeof(timeout));
    (void)setsockopt(state->driver_fd, SOL_SOCKET, SO_SNDTIMEO,
                     &timeout, sizeof(timeout));

    char error[160] = "";
    struct json_object *request = new_driver_request("capabilities");
    struct json_object *reply = driver_request(state, request, error, sizeof(error));
    json_object_put(request);
    if (!reply) {
        fprintf(stderr, "driver startup failed: %s\n", error);
        return -1;
    }
    struct json_object *name = NULL, *axes = NULL, *raw = NULL, *domains = NULL;
    if (!json_object_object_get_ex(reply, "name", &name) ||
        !json_object_object_get_ex(reply, "axes", &axes) ||
        !json_object_object_get_ex(reply, "raw", &raw) ||
        !json_object_object_get_ex(reply, "stop_domains", &domains) ||
        !json_object_is_type(domains, json_type_array) ||
        json_object_array_length(domains) != MOTORS_AXIS_COUNT) {
        fprintf(stderr, "invalid driver capabilities\n");
        json_object_put(reply);
        return -1;
    }
    memset(&state->caps, 0, sizeof(state->caps));
    snprintf(state->caps.name, sizeof(state->caps.name), "%s",
             json_object_get_string(name));
    state->caps.axes = (uint32_t)json_object_get_int64(axes);
    state->caps.supports_raw = json_object_get_boolean(raw);
    for (unsigned axis = 0; axis < MOTORS_AXIS_COUNT; ++axis) {
        state->caps.stop_domain[axis] = (uint32_t)json_object_get_int64(
            json_object_array_get_idx(domains, axis));
        state->default_speed[axis] = 63U;
    }
    struct json_object *speeds = NULL;
    if (json_object_object_get_ex(reply, "default_speeds", &speeds) &&
        json_object_is_type(speeds, json_type_array)) {
        size_t n = (size_t)json_object_array_length(speeds);
        if (n > MOTORS_AXIS_COUNT) n = MOTORS_AXIS_COUNT;
        for (size_t axis = 0; axis < n; ++axis) {
            int64_t sp = json_object_get_int64(json_object_array_get_idx(speeds, (int)axis));
            if (sp >= 1 && sp <= 63) state->default_speed[axis] = (unsigned)sp;
        }
    }
    json_object_put(reply);
    state->driver_ready = true;
    return 0;
}

static void wait_or_kill_driver(pid_t pid) {
    int status;
    for (int i = 0; i < 20; ++i) {
        if (waitpid(pid, &status, WNOHANG) == pid) return;
        struct timespec ts = {.tv_sec = 0, .tv_nsec = 10000000L};
        nanosleep(&ts, NULL);
    }
    kill(pid, SIGTERM);
    for (int i = 0; i < 20; ++i) {
        if (waitpid(pid, &status, WNOHANG) == pid) return;
        struct timespec ts = {.tv_sec = 0, .tv_nsec = 10000000L};
        nanosleep(&ts, NULL);
    }
    kill(pid, SIGKILL);
    (void)waitpid(pid, &status, 0);
}

static void reap_driver(struct daemon_state *state) {
    state->driver_ready = false;
    if (state->driver_fd >= 0) {
        close(state->driver_fd);
        state->driver_fd = -1;
    }
    if (state->driver_pid > 0) {
        wait_or_kill_driver(state->driver_pid);
        state->driver_pid = -1;
    }
}

static void recover_driver(struct daemon_state *state) {
    uint32_t lost_axes = state->caps.axes;
    fprintf(stderr, "motor driver connection lost; cancelling leases\n");
    for (unsigned i = 0; i < CLIENT_MAX; ++i) {
        struct client *client = &state->clients[i];
        uint32_t lost = client->leases & lost_axes;
        if (lost && client->subscribed)
            send_lease_revoked(client, lost, "driver_failure");
    }
    reap_driver(state);
    integrate_domain(state, lost_axes, true);
    clear_domain(state, lost_axes, true);
    for (unsigned attempt = 0; attempt < DRIVER_RESTART_MAX; ++attempt) {
        if (attempt > 0) {
            struct timespec ts = {.tv_sec = 0, .tv_nsec = 50000000L};
            nanosleep(&ts, NULL);
        }
        if (start_driver(state, state->driver_path,
                         state->driver_configuration) == 0) {
            state->next_recovery_ms = 0;
            fprintf(stderr, "motor driver recovered on attempt %u\n",
                    attempt + 1);
            return;
        }
        reap_driver(state);
    }
    state->next_recovery_ms = now_ms() + 1000;
    fprintf(stderr, "driver recovery failed after %u attempts; scheduling retry\n",
            DRIVER_RESTART_MAX);
}

static int open_server(struct daemon_state *state) {
    state->server = socket(AF_UNIX, SOCK_SEQPACKET | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
    if (state->server < 0) return -1;
    struct sockaddr_un address;
    memset(&address, 0, sizeof(address));
    address.sun_family = AF_UNIX;
    snprintf(address.sun_path, sizeof(address.sun_path), "%s", state->socket_path);
    unlink(state->socket_path);
    if (bind(state->server, (struct sockaddr *)&address, sizeof(address)) != 0) {
        fprintf(stderr, "bind %s: %s\n", state->socket_path, strerror(errno));
        return -1;
    }
    if (chmod(state->socket_path, 0660) != 0) {
        fprintf(stderr, "chmod %s: %s\n", state->socket_path, strerror(errno));
        return -1;
    }
    if (listen(state->server, CLIENT_MAX) != 0) {
        fprintf(stderr, "listen %s: %s\n", state->socket_path, strerror(errno));
        return -1;
    }
    return 0;
}

static void shutdown_daemon(struct daemon_state *state) {
    integrate_domain(state, (1U << MOTORS_AXIS_COUNT) - 1U, true);
    (void)pos_flush(state, true);
    for (unsigned i = 0; i < CLIENT_MAX; ++i) close_client(state, &state->clients[i]);
    if (state->server >= 0) close(state->server);
    if (state->socket_path[0]) unlink(state->socket_path);
    if (state->driver_fd >= 0) {
        char error[160] = "";
        struct json_object *request = new_driver_request("shutdown");
        struct json_object *reply = driver_request(state, request, error, sizeof(error));
        json_object_put(request);
        if (reply) json_object_put(reply);
        close(state->driver_fd);
        state->driver_fd = -1;
    }
    if (state->driver_pid > 0) {
        wait_or_kill_driver(state->driver_pid);
        state->driver_pid = -1;
    }
}

static void usage(const char *name) {
    fprintf(stderr, "Usage: %s --socket PATH --driver FILE --driver-config FILE\n", name);
}

int main(int argc, char **argv) {
    const char *driver_path = NULL;
    const char *configuration = NULL;
    struct daemon_state state;
    memset(&state, 0, sizeof(state));
    state.server = -1;
    state.driver_fd = -1;
    state.driver_pid = -1;
    state.pos_trusted = true;
    state.pos_tmp_path = getenv("MOTORSD_POS_TMP") ? getenv("MOTORSD_POS_TMP") : PTZ_POS_TMP_DEFAULT;
    state.pos_etc_path = getenv("MOTORSD_POS_ETC") ? getenv("MOTORSD_POS_ETC") : PTZ_POS_ETC_DEFAULT;
    state.limits_etc_path = getenv("MOTORSD_LIMITS_ETC") ? getenv("MOTORSD_LIMITS_ETC") : PTZ_LIMITS_ETC_DEFAULT;
    for (unsigned i = 0; i < CLIENT_MAX; ++i) state.clients[i].fd = -1;
    signal(SIGPIPE, SIG_IGN);

    for (int i = 1; i < argc; ++i) {
        if (!strcmp(argv[i], "--socket") && i + 1 < argc) {
            const char *path = argv[++i];
            if (strlen(path) >= sizeof(state.socket_path)) {
                fprintf(stderr, "socket path is too long\n");
                return 2;
            }
            snprintf(state.socket_path, sizeof(state.socket_path), "%s", path);
        }
        else if (!strcmp(argv[i], "--driver") && i + 1 < argc)
            driver_path = argv[++i];
        else if (!strcmp(argv[i], "--driver-config") && i + 1 < argc)
            configuration = argv[++i];
        else if (!strcmp(argv[i], "--pos-file") && i + 1 < argc)
            state.pos_tmp_path = argv[++i];
        else if (!strcmp(argv[i], "--pos-persist-file") && i + 1 < argc)
            state.pos_etc_path = argv[++i];
        else if (!strcmp(argv[i], "--limits-file") && i + 1 < argc)
            state.limits_etc_path = argv[++i];
        else {
            usage(argv[0]);
            return 2;
        }
    }
    if (!state.socket_path[0] || !driver_path || !configuration) {
        usage(argv[0]);
        return 2;
    }
    pos_load(&state);
    limits_load(&state);
    state.driver_path = driver_path;
    state.driver_configuration = configuration;
    if (start_driver(&state, driver_path, configuration) != 0) {
        shutdown_daemon(&state);
        return 1;
    }
    if (open_server(&state) != 0) {
        fprintf(stderr, "open server %s: %s\n", state.socket_path, strerror(errno));
        shutdown_daemon(&state);
        return 1;
    }

    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);
    fprintf(stderr, "motorsd: driver=%s socket=%s\n", state.caps.name, state.socket_path);

    while (!stop_requested) {
        struct pollfd descriptors[CLIENT_MAX + 2];
        descriptors[0].fd = state.server;
        descriptors[0].events = POLLIN;
        descriptors[1].fd = state.driver_fd;
        descriptors[1].events = POLLIN | POLLHUP | POLLERR;
        for (unsigned i = 0; i < CLIENT_MAX; ++i) {
            descriptors[i + 2].fd = state.clients[i].fd;
            descriptors[i + 2].events = POLLIN;
        }
        int result = poll(descriptors, CLIENT_MAX + 2, POLL_INTERVAL_MS);
        if (result < 0) {
            if (errno == EINTR) continue;
            break;
        }
        if (descriptors[0].revents & POLLIN) {
            int client_fd = accept4(state.server, NULL, NULL, SOCK_NONBLOCK | SOCK_CLOEXEC);
            if (client_fd >= 0) {
                unsigned slot = CLIENT_MAX;
                for (unsigned i = 0; i < CLIENT_MAX; ++i) {
                    if (state.clients[i].fd < 0) {
                        slot = i;
                        break;
                    }
                }
                if (slot < CLIENT_MAX) state.clients[slot].fd = client_fd;
                else close(client_fd);
            }
        }
        if (descriptors[1].revents & (POLLHUP | POLLERR | POLLNVAL))
            recover_driver(&state);
        else if (descriptors[1].revents & POLLIN)
            receive_driver_event(&state);
        for (unsigned i = 0; i < CLIENT_MAX; ++i) {
            struct client *client = &state.clients[i];
            short events = descriptors[i + 2].revents;
            if (client->fd < 0 || !events) continue;
            if (events & (POLLHUP | POLLERR | POLLNVAL)) {
                close_client(&state, client);
                continue;
            }
            if (events & POLLIN) {
                char message[MESSAGE_MAX + 1];
                struct iovec vector = {.iov_base = message, .iov_len = MESSAGE_MAX};
                struct msghdr header;
                memset(&header, 0, sizeof(header));
                header.msg_iov = &vector;
                header.msg_iovlen = 1;
                ssize_t length = recvmsg(client->fd, &header, MSG_TRUNC);
                if (length <= 0) close_client(&state, client);
                else if ((size_t)length > MESSAGE_MAX)
                    send_response(client, "", false, "message too large");
                else {
                    message[length] = '\0';
                    handle_request(&state, client, message);
                }
            }
        }
        process_deadlines(&state);
    }
    shutdown_daemon(&state);
    return 0;
}

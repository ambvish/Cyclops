#include "scan.h"
#include "uart.h"
#include "Timer.h"
#include "lcd.h"
#include "adc.h"
#include "ping.h"
#include "servo.h"
#include <stdio.h>
#include <math.h>

#define IR_SAMPLES 3
#define IR_GAP_MS 10

static float ir[181], cleaned[181];
static int first[181], last[181], object_count;
static const float ir_min = 7, ir_max = 65, edge = 5;
static int cancelled;

static void send_line(const char *text) {
    uart_sendStr(text);
    uart_sendStr("\r\n");
}

static int stop_requested(void) {
    if (!cancelled && poll_stop()) {
        cancelled = 1;
    }
    return cancelled;
}

static float read_ping_cm(void) {
    int cycles = ping_read();
    timer_waitMillis(5); // leave time between pings
    if (cycles <= 0) {
        return -1;
    }
    return cycles * 0.0010625f; // 34000 cm/s, round trip, 16 mhz
}

static float ir_distance(int raw_value) {
    // ir calibration table, raw adc -> cm
    const int raw_values[11] = {3835,3138,2150,1680,1399,1325,1190,1025,953,920,756};
    const int cm_values[11] = {5,10,15,20,25,30,35,40,45,50,55};
    int i = 0;
    float distance;

    if (raw_value <= raw_values[10]) {
        return -1; // farther than the table
    }
    while (i < 9 && raw_value < raw_values[i + 1]) {
        i++;
    }

    distance = cm_values[i] + (float)(raw_values[i] - raw_value)
             * (cm_values[i + 1] - cm_values[i])
             / (raw_values[i] - raw_values[i + 1]);

    if (distance < ir_min || distance > 50) {
        return -1; // outside the working range
    }
    return distance;
}

static void sort_readings(float values[], int count) {
    int i, j;
    float temp;

    for (i = 0; i < count - 1; i++) {
        for (j = i + 1; j < count; j++) {
            if (values[i] > values[j]) {
                temp = values[i];
                values[i] = values[j];
                values[j] = temp;
            }
        }
    }
}

static float read_ir(int angle) {
    int i;
    float values[IR_SAMPLES];

    servo_move(angle);
    for (i = 0; i < IR_SAMPLES; i++) {
        if (i > 0) {
            timer_waitMillis(IR_GAP_MS);
        }
        values[i] = ir_distance(adc_read());
    }
    sort_readings(values, IR_SAMPLES);

    if (values[1] < ir_min) {
        return -1;
    }
    if (values[0] < ir_min ||
        values[2] - values[1] < values[1] - values[0]) {
        return (values[1] + values[2]) / 2;
    }
    return (values[0] + values[1]) / 2;
}

static void clean_data(void) {
    int i;
    float values[3];

    for (i = 0; i <= 180; i++) {
        cleaned[i] = ir[i];
    }
    for (i = 1; i < 180; i++) {
        if (ir[i - 1] >= ir_min && ir[i] >= ir_min &&
            ir[i + 1] >= ir_min) {
            values[0] = ir[i - 1];
            values[1] = ir[i];
            values[2] = ir[i + 1];
            sort_readings(values, 3);
            cleaned[i] = values[1]; // remove isolated spikes
        }
    }
}

static void save_object(int start, int end,
                        float left_background, float right_background) {
    int i;
    float closest = ir_max, left_level, right_level;

    if (end < start) {
        return;
    }
    for (i = start; i <= end; i++) {
        if (cleaned[i] < closest) {
            closest = cleaned[i];
        }
    }

    left_level = (closest + left_background) / 2;
    right_level = (closest + right_background) / 2;

    while (start < end && cleaned[start] > left_level) {
        start++;
    }
    while (end > start && cleaned[end] > right_level) {
        end--;
    }
    if (end - start >= 4 && closest <= 50) { // at least 4 deg wide, inside ir range
        first[object_count] = start;
        last[object_count] = end;
        object_count++;
    }
}

static void detect_objects(void) {
    int angle = 0, begin, end, i, start, peak_angle;
    int gap, gap_count;
    float left_background, right_background;
    float peak, lowest, distance;
    object_count = 0;

    while (angle <= 180) {
        if (cleaned[angle] < ir_min) {
            angle++;
            continue;
        }

        begin = angle;
        while (angle < 180 && cleaned[angle + 1] >= ir_min) {
            angle++;
        }
        end = angle;
        start = begin;
        left_background = ir_max + edge;

        if (begin == 0) {
            start = -1;
            left_background = cleaned[begin];
        }
        peak = left_background;
        peak_angle = begin;
        lowest = cleaned[begin];
        gap = 0;
        gap_count = 0;

        for (i = begin; i <= end; i++) {
            distance = cleaned[i];

            if (start < 0) {
                if (distance >= peak) {
                    peak = distance;
                    peak_angle = i;
                }
                if (distance <= peak - edge) {
                    start = peak_angle + 1;
                    left_background = peak;
                    lowest = distance;
                }
            } else if (gap == 0) {
                if (distance < lowest) {
                    lowest = distance;
                }
                if (distance >= lowest + edge) {
                    peak = distance;
                    peak_angle = i;
                    gap = 1;
                    gap_count = 1;
                }
            } else {
                if (distance >= peak) {
                    peak = distance;
                    peak_angle = i;
                    gap_count++;
                } else if (distance > peak - edge) {
                    gap_count++;
                }

                if (distance <= peak - edge) {
                    if (gap_count >= 2) { // require a sustained gap
                        save_object(start, peak_angle - 1,
                                    left_background, peak);
                        start = peak_angle + 1;
                        left_background = peak;
                        lowest = distance;
                    } else if (distance < lowest) {
                        lowest = distance;
                    }
                    gap = 0;
                    gap_count = 0;
                }
            }
        }

        if (start >= 0) {
            right_background = ir_max + edge;
            if (end == 180) {
                right_background = cleaned[end];
                if (gap) {
                    right_background = peak;
                }
            }
            save_object(start, end,
                        left_background, right_background);
        }
        angle++;
    }
}

static int tenths(float value) {
    if (value < 0) {
        return -10;
    }
    return (int)(value * 10 + 0.5f);
}

static void fill_skipped(int step) {
    int a, b, i;

    for (a = 0; a < 180; a += step) {
        b = a + step > 180 ? 180 : a + step;
        for (i = a + 1; i < b; i++) {
            if (ir[a] >= ir_min && ir[b] >= ir_min) {
                ir[i] = ir[a] + (ir[b] - ir[a]) * (i - a) / (float)(b - a);
            } else {
                ir[i] = (i - a <= b - i) ? ir[a] : ir[b];
            }
        }
    }
}

int scan_run(int step) {
    int angle, i, object, middle, attempt;
    float readings[3], ping, width, sine, closest;
    char line[64];

    cancelled = 0;
    if (step < 1) {
        step = 1;
    }
    if (step > 5) {
        step = 5;
    }
    for (angle = 0; angle <= 180; angle++) {
        ir[angle] = -1;
    }

    for (angle = 0; angle <= 180; angle += step) {
        if (stop_requested()) {
            servo_move(90);
            return 0;
        }
        ir[angle] = read_ir(angle);
        sprintf(line, "S %d %d", angle, tenths(ir[angle]));
        send_line(line);
    }
    if (180 % step != 0) {
        ir[180] = read_ir(180);
        sprintf(line, "S 180 %d", tenths(ir[180]));
        send_line(line);
    }
    if (step > 1) {
        fill_skipped(step);
    }

    lcd_printf("checking objects");
    clean_data();
    detect_objects();

    for (object = 0; object < object_count; object++) {
        middle = (first[object] + last[object]) / 2;
        servo_move(middle);
        width = -1;
        ping = -1;

        for (attempt = 0; attempt < 3 && ping <= 0; attempt++) {
            for (i = 0; i < 3; i++) {
                readings[i] = read_ping_cm();
                if (stop_requested()) {
                    servo_move(90);
                    return 0;
                }
            }
            sort_readings(readings, 3);
            ping = readings[1];
        }

        closest = ir_max;
        for (i = first[object]; i <= last[object]; i++) {
            if (cleaned[i] >= ir_min && cleaned[i] < closest) {
                closest = cleaned[i];
            }
        }

        if (ping <= 0 || fabs(ping - closest) > 10) {
            ping = closest; // ping heard something behind the object
        }
        sine = sin((last[object] - first[object] + 1) * 3.14159265 / 360);
        width = 2 * ping * sine / (1 - sine);

        sprintf(line, "O %d %d %d %d %d %d %d", object + 1, first[object],
                last[object], middle, tenths(ping), tenths(width),
                tenths(closest));
        send_line(line);
    }

    servo_move(90);
    return 1;
}

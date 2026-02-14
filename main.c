/*
 * File:    main.c
 * Project: Multi-Level Parking Lot Controller
 * Target:  PIC18F8722 @ 40 MHz
 * 
 * Description:
 *   Firmware for a 4-level (A-D), 40-space smart parking lot.
 *   Communicates with a Python/Pygame simulator over USART at 115200 baud.
 *   Features include:
 *     - Real-time serial command parsing (Park, Exit, Subscribe)
 *     - FIFO car queue when all spots are full (max 16 cars)
 *     - Per-car fee calculation (1 TL per 250 ms of occupancy)
 *     - Reserved/subscribed spot management
 *     - Timer0-driven 100 ms periodic message transmission
 *     - ADC-driven potentiometer level selector (AN12)
 *     - PORTB interrupt-on-change for display mode toggle
 *     - Timer2-driven multiplexed 7-segment display
 */
#include "pragmas.h"
#include <xc.h>

/* ---------------------------------------------------------------------------
 *  Data structures
 * --------------------------------------------------------------------------- */

/* Represents a single car in the system, whether parked or queued. */
typedef struct {
    int plate;               /* 3-digit license plate ID (0-999) */
    unsigned long entry_time; /* tick count (in 100 ms units) when car entered */
    char is_subscribed;      /* 1 if car has a reserved subscription */
    char level;              /* parking level character ('A'-'D') */
    int spot;                /* 1-based spot number within that level */
} Car;

/* ---------------------------------------------------------------------------
 *  7-segment display multiplexing buffers (written in ISR, read by Timer2)
 * --------------------------------------------------------------------------- */
volatile unsigned char seg_buffer[4] = {0};   /* segment codes for digits D0-D3 */
volatile unsigned char seg_digit   = 0;       /* which digit is currently lit */

/* ---------------------------------------------------------------------------
 *  Forward declarations
 * --------------------------------------------------------------------------- */
void  handle_message_type(int message_code);

void  init_parking_lot(void);
void  init_reserved(void);

int   level_to_index(char level);

void  add_to_car_queue(int plate, char is_subscribed);
void  remove_from_car_queue(void);
void  process_next_car_in_queue(void);

void  enqueueMessage(char *msg, int len);
void  sendMessage(void);

void  process_command(volatile char *buf, unsigned char len);

void  __interrupt(high_priority) highPriorityISR(void);

void  init_int(void);
void  init_adc(void);

void  init_7segment(void);
void  init_display_timer(void);

void  refresh_display_full(int value);
void  refresh_display_2digits(int value);
void  display_7segment(void);

int   get_empty_spaces_for_level(char level);

Car  *find_parked_car(int plate);
void  remove_parked_car(int plate);

/* ---------------------------------------------------------------------------
 *  Timing and global state
 * --------------------------------------------------------------------------- */
int timer_counter = 0;             /* counts 100 ms ticks up to 5 for 500 ms ADC trigger */
unsigned long total_ticks = 0;     /* monotonic tick counter (each tick = 100 ms) */
char parking_lot_level = 'A';      /* most recent level assigned during parking */
char show_lot_level = 'A';         /* level currently selected by potentiometer */
int empty_spaces = 40;             /* total available spots across all 4 levels */

/* ---------------------------------------------------------------------------
 *  Circular message queue (outgoing serial messages)
 *  Messages are enqueued by command handlers and dequeued every 100 ms by the timer ISR.
 * --------------------------------------------------------------------------- */
char message_queue[20][12];        /* ring buffer of null-terminated messages */
int queue_size = 0;                /* number of messages currently enqueued */
int message_queue_head = 0;        /* index of next message to send */
int message_queue_tail = 0;        /* index for next message to enqueue */

/* Temporary variables used when building outgoing messages */
int current_plate = 0;
int current_spot = 0;
int parking_fee = 0;
int parking_duration = 0;
unsigned long total_money = 0;     /* accumulated parking revenue in TL */
char display_mode = 0;             /* 0 = show total money, 1 = show empty spaces */

/* ---------------------------------------------------------------------------
 *  Serial command receive buffer
 * --------------------------------------------------------------------------- */
volatile char command_text[16];
volatile unsigned char command_index = 0;
volatile unsigned char simulation_state = 0; /* 0 = WAITING, 1 = RUNNING, 2 = FINISHED */

/* ---------------------------------------------------------------------------
 *  Parking lot model
 *  parking_lot[level][spot] = plate number if occupied, -1 if empty.
 *  reserved[level][spot]    = plate number if reserved via subscription, -1 otherwise.
 * --------------------------------------------------------------------------- */
int parking_lot[4][10];
int reserved[4][10];

/* Initialize all parking spots to empty (-1). */
void init_parking_lot() {
    for (int i = 0; i < 4; i++) {
        for (int j = 0; j < 10; j++) {
            parking_lot[i][j] = -1;
        }
    }
}

/* Initialize all reserved slots to unassigned (-1). */
void init_reserved() {
    for (int i = 0; i < 4; i++) {
        for (int j = 0; j < 10; j++) {
            reserved[i][j] = -1;
        }
    }
}

/* ---------------------------------------------------------------------------
 *  FIFO car queue — holds up to 16 cars waiting for an available spot.
 *  Implemented as a circular buffer.
 * --------------------------------------------------------------------------- */
Car car_queue[16];
int car_queue_size = 0;
int car_queue_head = 0;
int car_queue_tail = 0;

/* ---------------------------------------------------------------------------
 *  Parked-car tracking array
 *  Stores entry time and subscription status for fee calculation on exit.
 * --------------------------------------------------------------------------- */
Car parked_cars[40];
int parked_cars_count = 0;

/* ---------------------------------------------------------------------------
 *  Utility: convert level character ('A'-'D') to array index (0-3).
 * --------------------------------------------------------------------------- */
int level_to_index(char level) {
    switch (level) {
        case 'A': return 0;
        case 'B': return 1;
        case 'C': return 2;
        case 'D': return 3;
        default:  return 3;
    }
}

/* ---------------------------------------------------------------------------
 *  Parked car lookup and removal (linear search through tracking array).
 * --------------------------------------------------------------------------- */

/* Find a parked car record by plate number. Returns NULL if not found. */
Car* find_parked_car(int plate) {
    for (int i = 0; i < parked_cars_count; i++) {
        if (parked_cars[i].plate == plate) {
            return &parked_cars[i];
        }
    }
    return NULL;
}

/* Remove a parked car from the tracking array by shifting elements left. */
void remove_parked_car(int plate) {
    for (int i = 0; i < parked_cars_count; i++) {
        if (parked_cars[i].plate == plate) {
            for (int j = i; j < parked_cars_count - 1; j++) {
                parked_cars[j] = parked_cars[j + 1];
            }
            parked_cars_count--;
            break;
        }
    }
}

/* ---------------------------------------------------------------------------
 *  Queue operations
 * --------------------------------------------------------------------------- */

/* Add a car to the FIFO waiting queue if not full. */
void add_to_car_queue(int plate, char is_subscribed) {
    if (car_queue_size < 16) {
        car_queue[car_queue_tail].plate = plate;
        car_queue[car_queue_tail].entry_time = total_ticks;
        car_queue[car_queue_tail].is_subscribed = is_subscribed;
        car_queue[car_queue_tail].level = parking_lot_level;
        car_queue[car_queue_tail].spot = 0;

        car_queue_tail = (car_queue_tail + 1) % 16;
        car_queue_size++;
    }
}

/* Remove the front car from the queue. */
void remove_from_car_queue() {
    if (car_queue_size > 0) {
        car_queue_head = (car_queue_head + 1) % 16;
        car_queue_size--;
    }
}

/*
 * Try to park the next car in the waiting queue.
 * Called after a car exits and frees a spot.
 * Subscribed cars are directed to their reserved spot; unsubscribed cars
 * get the first available unreserved spot across all levels.
 */
void process_next_car_in_queue() {
    if (car_queue_size == 0) return;

    Car* waiting_car = &car_queue[car_queue_head];

    /* Check if this car has a subscription */
    int has_subscription = 0;
    int sub_level = -1;
    int sub_spot = -1;

    for (int l = 0; l < 4; l++) {
        for (int s = 0; s < 10; s++) {
            if (reserved[l][s] == waiting_car->plate) {
                has_subscription = 1;
                sub_level = l;
                sub_spot = s;
                break;
            }
        }
        if (has_subscription) break;
    }

    int parked = 0;

    if (has_subscription && parking_lot[sub_level][sub_spot] == -1) {
        /* Park subscribed car in its reserved spot */
        parking_lot[sub_level][sub_spot] = waiting_car->plate;

        parked_cars[parked_cars_count].plate = waiting_car->plate;
        parked_cars[parked_cars_count].entry_time = total_ticks;
        parked_cars[parked_cars_count].is_subscribed = 1;
        parked_cars[parked_cars_count].level = 'A' + sub_level;
        parked_cars[parked_cars_count].spot = sub_spot + 1;
        parked_cars_count++;

        empty_spaces--;

        current_plate = waiting_car->plate;
        parking_lot_level = 'A' + sub_level;
        current_spot = sub_spot + 1;
        handle_message_type(2); /* Send Parking Space message */

        parked = 1;
    } else if (!has_subscription) {
        /* Scan all levels for the first unreserved empty spot */
        for (int lvl = 0; lvl < 4 && !parked; lvl++) {
            for (int spot = 0; spot < 10; spot++) {
                if (parking_lot[lvl][spot] == -1 && reserved[lvl][spot] == -1) {
                    parking_lot[lvl][spot] = waiting_car->plate;

                    parked_cars[parked_cars_count].plate = waiting_car->plate;
                    parked_cars[parked_cars_count].entry_time = total_ticks;
                    parked_cars[parked_cars_count].is_subscribed = 0;
                    parked_cars[parked_cars_count].level = 'A' + lvl;
                    parked_cars[parked_cars_count].spot = spot + 1;
                    parked_cars_count++;

                    empty_spaces--;

                    current_plate = waiting_car->plate;
                    parking_lot_level = 'A' + lvl;
                    current_spot = spot + 1;
                    handle_message_type(2); /* Send Parking Space message */

                    parked = 1;
                    break;
                }
            }
        }
    }

    if (parked) {
        remove_from_car_queue();
    }
}

/* ---------------------------------------------------------------------------
 *  Outgoing message queue (circular buffer of formatted serial messages)
 * --------------------------------------------------------------------------- */

/* Enqueue a formatted message string into the ring buffer. */
void enqueueMessage(char *msg, int len) {
    if (queue_size < 10) {
        for (int i = 0; i < len; i++) {
            message_queue[message_queue_tail][i] = msg[i];
        }
        message_queue[message_queue_tail][len] = '\0';

        message_queue_tail = (message_queue_tail + 1) % 20;
        queue_size++;
    }
}

/*
 * Build and enqueue a protocol message based on the message code:
 *   1 = Empty Space  ($EMPCC#)        — CC = available spaces
 *   2 = Parking Space ($SPCXXXYZZ#)   — XXX = plate, Y = level, ZZ = spot
 *   3 = Parking Fee   ($FEEXXXMMM#)   — XXX = plate, MMM = fee in TL
 *   4 = Reserved      ($RESXXXMM#)    — XXX = plate, MM = subscription fee
 */
void handle_message_type(int message_code) {
    switch (message_code) {

        /* Empty Space message — sent when no other messages are pending */
        case 1:
        {
            char empty_msg[8] = "$EMPCC#";
            empty_msg[4] = '0' + (empty_spaces / 10);
            empty_msg[5] = '0' + (empty_spaces % 10);
            enqueueMessage(empty_msg, 7);
            break;
        }

        /* Parking Space message — confirms where a car was parked */
        case 2:
        {
            char parking_space_msg[12] = "$SPCXXXYZZ#";
            parking_space_msg[4] = '0' + (current_plate / 100);
            parking_space_msg[5] = '0' + ((current_plate / 10) % 10);
            parking_space_msg[6] = '0' + (current_plate % 10);
            parking_space_msg[7] = parking_lot_level;
            parking_space_msg[8] = '0' + (current_spot / 10);
            parking_space_msg[9] = '0' + (current_spot % 10);
            enqueueMessage(parking_space_msg, 11);
            break;
        }

        /* Parking Fee message — sent when a car exits */
        case 3:
        {
            char parking_fee_msg[12] = "$FEEXXXMMM#";
            parking_fee_msg[4] = '0' + (current_plate / 100);
            parking_fee_msg[5] = '0' + ((current_plate / 10) % 10);
            parking_fee_msg[6] = '0' + (current_plate % 10);
            parking_fee_msg[7] = '0' + (parking_fee / 100);
            parking_fee_msg[8] = '0' + ((parking_fee / 10) % 10);
            parking_fee_msg[9] = '0' + (parking_fee % 10);
            enqueueMessage(parking_fee_msg, 11);
            if (parking_fee > 0) {
                total_money += parking_fee;
            }
            break;
        }

        /* Reserved message — confirms subscription result */
        case 4:
        {
            char reserved_msg[11] = "$RESXXXMM#";
            reserved_msg[4] = '0' + (current_plate / 100);
            reserved_msg[5] = '0' + ((current_plate / 10) % 10);
            reserved_msg[6] = '0' + (current_plate % 10);
            reserved_msg[7] = '0' + (parking_duration / 10);
            reserved_msg[8] = '0' + (parking_duration % 10);
            enqueueMessage(reserved_msg, 10);
            break;
        }
    }
}

/*
 * Transmit the next queued message over USART, or send an Empty Space
 * status message if no other messages are pending.
 * Called every 100 ms from the Timer0 ISR.
 */
void sendMessage() {
    if (simulation_state == 2) {
        return; /* Do not transmit after END command */
    }

    if (queue_size > 0) {
        /* Wait for any ongoing transmission, then enable TX */
        while (TXSTA1bits.TRMT == 0);
        TXSTA1bits.TXEN = 1;

        /* Send each character of the message */
        for (int i = 0; message_queue[message_queue_head][i] != '\0'; i++) {
            while (!PIR1bits.TX1IF);
            TXREG1 = message_queue[message_queue_head][i];
        }

        while (TXSTA1bits.TRMT == 0); /* Wait for last byte */
        TXSTA1bits.TXEN = 0;

        message_queue_head = (message_queue_head + 1) % 20;
        queue_size--;
    } else {
        /* No pending messages — send current empty space count */
        handle_message_type(1);
    }
}

/* ---------------------------------------------------------------------------
 *  Command parser
 *  Parses incoming serial commands delimited by '$' and '#'.
 *  Supported commands:
 *    $GO#        — start simulation
 *    $END#       — stop simulation
 *    $PRKXXX#    — park car with plate XXX
 *    $EXTXXX#    — exit car with plate XXX
 *    $SUBXXXYZZ# — subscribe car XXX to level Y, spot ZZ
 * --------------------------------------------------------------------------- */
void process_command(volatile char *buf, unsigned char len) {

    /* GO command — transition to RUNNING state */
    if (len == 4 && buf[0] == '$' && buf[1] == 'G' && buf[2] == 'O' && buf[3] == '#') {
        simulation_state = 1;

    /* END command — transition to FINISHED state */
    } else if (len == 5 && buf[0] == '$' && buf[1] == 'E' && buf[2] == 'N' && buf[3] == 'D' && buf[4] == '#') {
        simulation_state = 2;

    /* PARK command — park a car or add to waiting queue */
    } else if (len == 8 && buf[0] == '$' && buf[1] == 'P' && buf[2] == 'R' && buf[3] == 'K' && buf[7] == '#') {
        int plate = (buf[4] - '0') * 100 + (buf[5] - '0') * 10 + (buf[6] - '0');

        /* Ignore if this plate is already in the queue */
        for (int i = 0; i < car_queue_size; i++) {
            if (car_queue[i].plate == plate) {
                return;
            }
        }

        /* Check if car has a subscription for a reserved spot */
        int is_subscribed = 0;
        int sub_level = -1;
        int sub_spot = -1;

        for (int l = 0; l < 4; l++) {
            for (int s = 0; s < 10; s++) {
                if (reserved[l][s] == plate) {
                    is_subscribed = 1;
                    sub_level = l;
                    sub_spot = s;
                    break;
                }
            }
            if (is_subscribed) break;
        }

        int parked = 0;

        if (is_subscribed && parking_lot[sub_level][sub_spot] == -1) {
            /* Park directly in the reserved spot */
            parking_lot[sub_level][sub_spot] = plate;

            parked_cars[parked_cars_count].plate = plate;
            parked_cars[parked_cars_count].entry_time = total_ticks;
            parked_cars[parked_cars_count].is_subscribed = 1;
            parked_cars[parked_cars_count].level = 'A' + sub_level;
            parked_cars[parked_cars_count].spot = sub_spot + 1;
            parked_cars_count++;

            empty_spaces--;

            current_plate = plate;
            parking_lot_level = 'A' + sub_level;
            current_spot = sub_spot + 1;
            handle_message_type(2);

            parked = 1;
        } else if (!is_subscribed) {
            /* Find the first available non-reserved spot across all levels */
            for (int lvl = 0; lvl < 4 && !parked; lvl++) {
                for (int spot = 0; spot < 10 && !parked; spot++) {
                    if (parking_lot[lvl][spot] == -1 && reserved[lvl][spot] == -1) {
                        parking_lot[lvl][spot] = plate;

                        parked_cars[parked_cars_count].plate = plate;
                        parked_cars[parked_cars_count].entry_time = total_ticks;
                        parked_cars[parked_cars_count].is_subscribed = 0;
                        parked_cars[parked_cars_count].level = 'A' + lvl;
                        parked_cars[parked_cars_count].spot = spot + 1;
                        parked_cars_count++;

                        empty_spaces--;

                        parking_lot_level = 'A' + lvl;
                        current_plate = plate;
                        current_spot = spot + 1;
                        handle_message_type(2);

                        parked = 1;
                        break;
                    }
                }
            }
        }

        /* If no spot was found, place the car in the FIFO queue */
        if (!parked) {
            add_to_car_queue(plate, is_subscribed);
        }

    /* EXIT command — remove a car and calculate its fee */
    } else if (len == 8 && buf[0] == '$' && buf[1] == 'E' && buf[2] == 'X' && buf[3] == 'T' && buf[7] == '#') {
        int plate = (buf[4] - '0') * 100 + (buf[5] - '0') * 10 + (buf[6] - '0');

        for (int i = 0; i < 4; i++) {
            for (int j = 0; j < 10; j++) {
                if (parking_lot[i][j] == plate) {

                    /* Calculate parking fee: 1 TL per 250 ms, minimum 1 TL */
                    Car* parked_car = find_parked_car(plate);
                    if (parked_car != NULL) {
                        if (!parked_car->is_subscribed) {
                            unsigned long duration_ms = (total_ticks - parked_car->entry_time) * 100;
                            parking_fee = (duration_ms / 250) + 1;
                            if (parking_fee > 999) parking_fee = 999;
                        } else {
                            parking_fee = 0; /* Subscribed cars park for free */
                        }
                        remove_parked_car(plate);
                    } else {
                        parking_fee = 0;
                    }

                    /* Free the spot and send fee message */
                    parking_lot[i][j] = -1;
                    empty_spaces++;

                    current_plate = plate;
                    handle_message_type(3);

                    /* Check if a queued car can now be parked */
                    process_next_car_in_queue();
                    return;
                }
            }
        }

    /* SUBSCRIBE command — reserve a specific spot for a car */
    } else if (len == 11 && buf[0] == '$' && buf[1] == 'S' && buf[2] == 'U' && buf[3] == 'B' && buf[10] == '#') {
        int plate = (buf[4] - '0') * 100 + (buf[5] - '0') * 10 + (buf[6] - '0');
        char level = buf[7];
        int spot = (buf[8] - '0') * 10 + (buf[9] - '0');
        int lvl_idx = level_to_index(level);

        if (parking_lot[lvl_idx][spot - 1] == -1 && reserved[lvl_idx][spot - 1] == -1) {
            /* Spot is available — reserve it and charge 50 TL */
            reserved[lvl_idx][spot - 1] = plate;
            current_plate = plate;
            total_money += 50;
            parking_duration = 50;
            handle_message_type(4);
        } else {
            /* Spot occupied or already reserved — subscription fails (0 TL) */
            current_plate = plate;
            parking_duration = 0;
            handle_message_type(4);
        }
    }
}

/* ---------------------------------------------------------------------------
 *  Interrupt Service Routine (high priority)
 *  Handles: USART RX, Timer0 (100 ms), Timer2 (7-seg mux), ADC, PORTB change
 * --------------------------------------------------------------------------- */
void __interrupt(high_priority) highPriorityISR(void) {

    /* --- USART Receive: buffer incoming bytes between '$' and '#' ---------- */
    if (PIR1bits.RC1IF == 1) {
        /* Handle overrun/framing errors by toggling CREN */
        if (RCSTA1bits.OERR == 1 || RCSTA1bits.FERR == 1) {
            RCSTA1bits.CREN = 0;
            RCSTA1bits.FERR = 0;
            RCSTA1bits.OERR = 0;
            RCSTA1bits.CREN = 1;
        }
        char rcvd_chr = RCREG1;
        PIR1bits.RC1IF = 0;

        if (simulation_state != 2) {
            if (rcvd_chr == '$') {
                command_index = 0;
                command_text[command_index++] = rcvd_chr;
            } else if (command_index > 0 && command_index < 16) {
                command_text[command_index++] = rcvd_chr;
                if (rcvd_chr == '#') {
                    process_command(command_text, command_index);
                    command_index = 0;
                }
            }
        }
    }

    /* --- Timer0: fires every 100 ms for periodic message transmission ------ */
    if (INTCONbits.TMR0IF == 1) {
        INTCONbits.TMR0IF = 0;

        /*
         * Reload Timer0 for the next 100 ms interval.
         * At 40 MHz with 4:1 internal divider → 10 MHz instruction clock.
         * With 1:16 prescaler → 625,000 counts per second.
         * 100 ms = 62,500 counts → start value = 65,536 - 62,500 = 3,036.
         * Hex 0x0BDB = 3035 (compensating for interrupt latency).
         */
        TMR0H = 0b00001011;
        TMR0L = 0b11011011;

        timer_counter++;
        total_ticks++;

        sendMessage();

        /* Every 500 ms (5 × 100 ms), trigger an ADC conversion */
        if (timer_counter == 5) {
            timer_counter = 0;
            ADCON0bits.GODONE = 1;
        }
    }

    /* --- ADC complete: map potentiometer value to parking level ------------ */
    if (PIR1bits.ADIF == 1) {
        PIR1bits.ADIF = 0;
        unsigned int adc_result = (ADRESH << 8) + ADRESL;

        if (adc_result < 256)       show_lot_level = 'A';
        else if (adc_result < 512)  show_lot_level = 'B';
        else if (adc_result < 768)  show_lot_level = 'C';
        else                        show_lot_level = 'D';
    }

    /* --- PORTB interrupt-on-change: toggle display mode on RB4 release ---- */
    if (INTCONbits.RBIF == 1) {
        INTCONbits.RBIF = 0;

        static char prev_rb4 = 1;
        char curr_rb4 = PORTBbits.RB4;

        /* Detect falling edge (button press = 1→0 transition) */
        if (prev_rb4 == 1 && curr_rb4 == 0) {
            display_mode ^= 1; /* Toggle between money display and empty-space display */
        }

        prev_rb4 = curr_rb4;
    }

    /* --- Timer2: multiplex 7-segment display digits (rapid cycling) ------- */
    if (PIR1bits.TMR2IF) {
        PIR1bits.TMR2IF = 0;

        LATH = 0x00;                           /* Blank all digits first (prevent ghosting) */
        LATJ = seg_buffer[seg_digit];          /* Load segment pattern */
        LATH = (1 << seg_digit);               /* Enable the current digit */
        seg_digit = (seg_digit + 1) & 0x03;    /* Advance to next digit (0→1→2→3→0...) */
    }
}

/* ---------------------------------------------------------------------------
 *  Peripheral initialization
 * --------------------------------------------------------------------------- */

/*
 * Configure USART1, Timer0, and PORTB interrupt-on-change.
 *
 * USART1: 115200 baud, 8N1, high-speed async mode.
 *   SPBRG1 = 21 gives 115200 bps at 40 MHz with BRG16=0 and BRGH=1.
 *
 * Timer0: 16-bit mode, 1:16 prescaler → 100 ms period.
 *
 * PORTB: RB4 configured as input with pull-ups enabled for button toggling.
 */
void init_int() {
    /* USART1 pin directions */
    TRISCbits.RC7 = 1; /* RX1 = input */
    TRISCbits.RC6 = 0; /* TX1 = output */

    /* USART1 configuration: 115200 baud, 8-bit, async, high-speed */
    TXSTA1 = 0x24;      /* BRGH=1, TX not yet enabled, async mode */
    RCSTA1 = 0x90;      /* Serial port enabled, continuous receive */
    BAUDCON1bits.BRG16 = 0;
    SPBRG1 = 21;        /* Baud rate = Fosc / (16 * (SPBRG+1)) = 40M / (16*22) ≈ 113636 */

    /* Interrupt configuration */
    INTCON = 0;
    PIE1bits.TX1IE = 1; /* USART transmit interrupt enable */
    PIE1bits.RC1IE = 1; /* USART receive interrupt enable */
    PIR1 = 0;           /* Clear all peripheral interrupt flags */

    INTCONbits.PEIE = 1; /* Enable peripheral interrupts */
    INTCONbits.GIE = 1;  /* Global interrupt enable */

    /* Timer0: 16-bit, 1:16 prescaler, preloaded for 100 ms */
    T0CON = 0b10000011;
    TMR0H = 0b00001011;  /* Start value = 3035 (0x0BDB) */
    TMR0L = 0b11011011;
    INTCONbits.TMR0IE = 1;
    INTCONbits.TMR0IF = 0;

    /* PORTB RB4: input with pull-up, interrupt-on-change enabled */
    TRISBbits.TRISB4 = 1;
    INTCON2bits.RBPU = 0;  /* Enable weak pull-ups on PORTB */
    INTCONbits.RBIF = 0;
    INTCONbits.RBIE = 1;
}

/*
 * Configure the ADC module for reading the potentiometer on AN12 (PORTH4).
 * 10-bit right-justified result, Fosc/32 conversion clock, 12 TAD acquisition.
 */
void init_adc() {
    TRISH = 0x10;       /* RH4 (AN12) as input */
    ADCON0 = 0x31;      /* Channel 12 selected, ADC enabled */
    ADCON1 = 0x00;      /* All pins analog */
    ADCON2 = 0xAA;      /* Right-justified, 12 TAD, Fosc/32 */
    ADRESH = 0x00;
    ADRESL = 0x00;

    PIE1bits.ADIE = 1;  /* Enable ADC interrupt */
    PIR1bits.ADIF = 0;
}

/* ---------------------------------------------------------------------------
 *  7-segment display
 * --------------------------------------------------------------------------- */

/* Lookup table: common-cathode segment patterns for digits 0-9.
 * Bit mapping: gfedcba  (bit 0 = segment a, bit 6 = segment g) */
const unsigned char SEGMENT_CODES[10] = {
    0b00111111, /* 0 */
    0b00000110, /* 1 */
    0b01011011, /* 2 */
    0b01001111, /* 3 */
    0b01100110, /* 4 */
    0b01101101, /* 5 */
    0b01111101, /* 6 */
    0b00000111, /* 7 */
    0b01111111, /* 8 */
    0b01101111  /* 9 */
};

/* Count empty spots on a specific level (for display mode 1). */
int get_empty_spaces_for_level(char level) {
    int level_idx = level_to_index(level);
    int count = 0;
    for (int spot = 0; spot < 10; spot++) {
        if (parking_lot[level_idx][spot] == -1) {
            count++;
        }
    }
    return count;
}

/* Load all 4 digit buffers with a value 0-9999. */
void refresh_display_full(int value) {
    if (value > 9999) value = 9999;
    seg_buffer[0] = SEGMENT_CODES[(value / 1000) % 10];
    seg_buffer[1] = SEGMENT_CODES[(value / 100)  % 10];
    seg_buffer[2] = SEGMENT_CODES[(value / 10)   % 10];
    seg_buffer[3] = SEGMENT_CODES[value % 10];
}

/* Load only the rightmost 2 digits with a value 0-99. */
void refresh_display_2digits(int value) {
    if (value > 99) value = 99;
    seg_buffer[0] = 0;  /* Blank */
    seg_buffer[1] = 0;  /* Blank */
    seg_buffer[2] = SEGMENT_CODES[(value / 10) % 10];
    seg_buffer[3] = SEGMENT_CODES[value % 10];
}

/*
 * Update the 7-segment display content based on current mode.
 * Mode 0: total accumulated revenue (all 4 digits).
 * Mode 1: empty spaces for the potentiometer-selected level (2 digits).
 * Display stays blank until simulation starts.
 */
void display_7segment() {
    if (simulation_state == 0) {
        LATH = 0x00;
        LATJ = 0x00;
    }

    if (display_mode == 0) {
        refresh_display_full((int)total_money);
    } else {
        int empty_count = get_empty_spaces_for_level(show_lot_level);
        refresh_display_2digits(empty_count);
    }
}

/* Configure PORTJ (segments) and PORTH[0:3] (digit enables) as outputs. */
void init_7segment() {
    TRISJ = 0x00;           /* PORTJ = segment outputs */
    TRISHbits.TRISH0 = 0;   /* Digit D0 enable */
    TRISHbits.TRISH1 = 0;   /* Digit D1 enable */
    TRISHbits.TRISH2 = 0;   /* Digit D2 enable */
    TRISHbits.TRISH3 = 0;   /* Digit D3 enable */
    TRISHbits.TRISH5 = 1;
    TRISHbits.TRISH6 = 1;
    TRISHbits.TRISH7 = 1;

    LATJ = 0x00;
    LATH = 0x00;
}

/*
 * Timer2 drives the 7-segment multiplex at a rate fast enough to avoid flicker.
 * With prescaler 1:16, postscaler 1:1, PR2 = 124 → ~5 ms per digit refresh.
 */
void init_display_timer(void) {
    T2CON = 0b00000111;        /* Timer2 on, 1:16 prescaler */
    PR2   = 124;               /* Period register */
    TMR2  = 0;

    PIR1bits.TMR2IF = 0;
    PIE1bits.TMR2IE = 1;       /* Enable Timer2 interrupt */
    T2CONbits.TMR2ON = 1;
}

/* ---------------------------------------------------------------------------
 *  Main entry point
 * --------------------------------------------------------------------------- */
void main(void) {
    init_adc();
    init_int();
    init_parking_lot();
    init_reserved();
    parked_cars_count = 0;
    init_7segment();
    init_display_timer();

    /* Main loop: continuously update the 7-segment display content.
     * All other work (serial I/O, parking logic) is handled in ISRs. */
    while (1) {
        display_7segment();
    }

    return;
}
#ifndef RS30X_H
#define RS30X_H

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

#define RS30X_BAUDRATE 115200
#define RS30X_DIAGNOSTIC_RX_CAPACITY 128
#define RS30X_REQUEST_PACKET_CAPACITY 16
#define RS30X_REPLY_PACKET_CAPACITY 80

#define RS30X_RECEIVE_ERROR (-1)
#define RS30X_RECEIVE_PENDING 0
#define RS30X_RECEIVE_COMPLETE 1

typedef enum {
    RS30X_REPLY_NONE = 0x00,
    RS30X_REPLY_ACK = 0x01,
    RS30X_REPLY_MEM_00_29 = 0x03,
    RS30X_REPLY_MEM_30_59 = 0x05,
    RS30X_REPLY_MEM_20_29 = 0x07,
    RS30X_REPLY_MEM_42_59 = 0x09,
    RS30X_REPLY_MEM_30_41 = 0x0B,
    RS30X_REPLY_MEM_60_127 = 0x0D
} rs30x_reply_mode_t;

/**
 * @brief Servo parameter structure for simultaneous multi-servo movement.
 */
typedef struct {
    uint8_t id;
    int16_t pos;
    int16_t time; // -1 means no time specified
} rs30x_param_t;

/**
 * @brief RS30X controller structure.
 */
typedef struct {
    int serial_fd;
    char device_path[256];
    size_t status_bytes_received;
    size_t last_transaction_bytes_received;
    uint8_t last_transaction_rx_data[RS30X_DIAGNOSTIC_RX_CAPACITY];
    size_t last_transaction_rx_data_size;
    int last_transaction_rx_data_truncated;
    uint32_t last_position_send_us;
    uint32_t last_position_reply_us;
    uint8_t pending_request[RS30X_REQUEST_PACKET_CAPACITY];
    uint8_t pending_echo_window[RS30X_REQUEST_PACKET_CAPACITY];
    uint8_t pending_reply[RS30X_REPLY_PACKET_CAPACITY];
    size_t pending_request_size;
    size_t pending_reply_size;
    size_t pending_reply_data_size;
    size_t pending_reply_bytes;
    size_t pending_echo_window_size;
    uint8_t pending_id;
    uint8_t pending_address;
    int pending_echo_found;
    int pending_reply_active;
    int pending_reply_type;
    uint8_t status[256][12]; // Memory map bytes 42 through 53
    int has_status[256];
} rs30x_controller_t;

/**
 * @brief Initialize the controller.
 * @param con Pointer to the controller structure.
 * @param device Device path (if NULL, checks RS30X_SERIAL_DEVICE environment variable).
 * @return 0 on success, -1 on failure.
 */
int rs30x_init(rs30x_controller_t *con, const char *device);

/**
 * @brief Close the controller and release serial port.
 */
void rs30x_close(rs30x_controller_t *con);

/**
 * @brief Initialize memory map.
 */
int rs30x_init_mem_map(rs30x_controller_t *con, uint8_t id);

/**
 * @brief Set reply delay.
 */
int rs30x_set_reply_delay(rs30x_controller_t *con, uint8_t id, uint8_t delay);

/**
 * @brief Set clockwise and counterclockwise compliance slopes.
 * @param cw Clockwise slope in degrees (0 to 255).
 * @param ccw Counterclockwise slope in degrees (0 to 255).
 * Settings are not committed to Flash ROM.
 */
int rs30x_set_compliance_slope(rs30x_controller_t *con, uint8_t id,
                               uint8_t cw, uint8_t ccw);

/**
 * @brief Set the punch value.
 * @param punch Punch in 0.01% of maximum torque (0 to 10000).
 * Settings are not committed to Flash ROM.
 */
int rs30x_set_punch(rs30x_controller_t *con, uint8_t id, uint16_t punch);

/**
 * @brief Set servo ID.
 */
int rs30x_set_servo_id(rs30x_controller_t *con, uint8_t id, uint8_t dest);

/**
 * @brief Commit settings to Flash ROM.
 */
int rs30x_commit_to_flash(rs30x_controller_t *con, uint8_t id);

/**
 * @brief Restart servo.
 */
int rs30x_restart(rs30x_controller_t *con, uint8_t id);

/**
 * @brief Turn torque ON.
 */
int rs30x_torque_on(rs30x_controller_t *con, uint8_t id);

/**
 * @brief Turn torque OFF.
 */
int rs30x_torque_off(rs30x_controller_t *con, uint8_t id);

/**
 * @brief Move a single servo.
 * @param time Movement time in ms (-1 for default/unspecified).
 */
int rs30x_move_single(rs30x_controller_t *con, uint8_t id, int16_t pos, int16_t time);

/**
 * @brief Move a single servo and request a reply in the same packet.
 * @param reply_flags One of rs30x_reply_mode_t.
 * @return 0 on successful send, -1 on failure.
 */
int rs30x_move_single_with_reply(rs30x_controller_t *con, uint8_t id,
                                 int16_t pos, int16_t time,
                                 uint8_t reply_flags);

/**
 * @brief Process currently available bytes from a move reply without waiting.
 * @param out_flags Optional reply packet flags output.
 * @param out_data Reply payload destination.
 * @param inout_data_len Payload capacity on input and actual/required size on output.
 *        If the capacity is too small, ENOSPC is returned and the pending reply
 *        remains available for a retry with a larger buffer.
 * @return RS30X_RECEIVE_COMPLETE, RS30X_RECEIVE_PENDING, or RS30X_RECEIVE_ERROR.
 */
int rs30x_receive_move_reply(rs30x_controller_t *con, uint8_t *out_flags,
                             uint8_t *out_data, size_t *inout_data_len);

/**
 * @brief Move multiple servos simultaneously using a long packet.
 */
int rs30x_move_multi(rs30x_controller_t *con, const rs30x_param_t *params, size_t count);

/**
 * @brief Send a servo status request without waiting for its reply.
 */
int rs30x_get_status(rs30x_controller_t *con, uint8_t id);

/**
 * @brief Send a present-position request without waiting for its reply.
 */
int rs30x_get_position(rs30x_controller_t *con, uint8_t id);

/**
 * @brief Process currently available reply bytes without waiting.
 * Call the matching receive function after sending a request. If the reply is
 * incomplete, partial data is retained so another receive call can continue.
 * Sending a new request replaces any unfinished reply.
 * @return RS30X_RECEIVE_COMPLETE when a valid reply is ready,
 *         RS30X_RECEIVE_PENDING when more reply bytes are needed,
 *         or RS30X_RECEIVE_ERROR on an I/O or packet validation failure.
 */
int rs30x_receive_position(rs30x_controller_t *con, int16_t *pos_current);
int rs30x_receive_status(rs30x_controller_t *con);

#ifdef __cplusplus
}
#endif

#endif /* RS30X_H */

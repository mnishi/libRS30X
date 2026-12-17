#ifndef RS30X_H
#define RS30X_H

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

#define RS30X_BAUDRATE 115200
#define RS30X_DIAGNOSTIC_RX_CAPACITY 128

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
    uint8_t status[256][14]; // Memory map bytes 30 through 43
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
 * @brief Move multiple servos simultaneously using a long packet.
 */
int rs30x_move_multi(rs30x_controller_t *con, const rs30x_param_t *params, size_t count);

/**
 * @brief Get servo status.
 */
int rs30x_get_status(rs30x_controller_t *con, uint8_t id);

/**
 * @brief Request and return the servo's present position.
 */
int rs30x_get_position(rs30x_controller_t *con, uint8_t id,
                       int16_t *pos_current);

#ifdef __cplusplus
}
#endif

#endif /* RS30X_H */

#include "rs30x.h"
#include <stdio.h>
#include <unistd.h>

int main(void) {
    uint8_t id = 1;
    rs30x_controller_t con;

    if (rs30x_init(&con, NULL) < 0) {
        fprintf(stderr, "Failed to initialize RS30X controller\n");
        return 1;
    }

    rs30x_torque_on(&con, id);

    rs30x_move_single(&con, id, 0, 0);
    sleep(2);

    rs30x_move_single(&con, id, 900, -1);
    sleep(2);

    rs30x_move_single(&con, id, -150, -1);
    sleep(2);

    rs30x_move_single(&con, id, 900, 500);
    sleep(5);

    rs30x_move_single(&con, id, -1200, 1000);
    sleep(10);

    rs30x_param_t params[3] = {
        {1, 100, -1},
        {2, 100, -1},
        {5, 500, -1}
    };
    rs30x_move_multi(&con, params, 3);
    sleep(10);

    rs30x_torque_off(&con, id);
    rs30x_close(&con);

    printf("move sample completed successfully.\n");
    return 0;
}

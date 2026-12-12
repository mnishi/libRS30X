#include "rs30x.h"
#include <stdio.h>
#include <stdlib.h>
#include <libgen.h>

int main(int argc, char *argv[]) {
    uint8_t id = 1;
    uint8_t dest_id = 0;

    if (argc < 2) {
        printf("Usage: %s dest_id [ src_id ]\n", basename(argv[0]));
        return 1;
    } else if (argc == 3) {
        id = (uint8_t)atoi(argv[2]);
    }

    dest_id = (uint8_t)atoi(argv[1]);

    rs30x_controller_t con;
    if (rs30x_init(&con, NULL) < 0) {
        fprintf(stderr, "Failed to initialize RS30X controller\n");
        return 1;
    }

    rs30x_init_mem_map(&con, id);
    rs30x_set_servo_id(&con, id, dest_id);
    rs30x_commit_to_flash(&con, dest_id);
    rs30x_restart(&con, dest_id);

    rs30x_close(&con);

    printf("Change servo ID from %u to %u completed successfully.\n", id, dest_id);
    return 0;
}

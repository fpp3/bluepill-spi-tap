#ifndef SERPROG_H
#define SERPROG_H

#include <stdint.h>

typedef struct {
    uint32_t spi_ops;
    uint32_t bytes_written;
    uint32_t bytes_read;
    uint32_t errors;
} serprog_stats_t;

void serprog_init(void);
void serprog_poll(void);
void serprog_get_stats(serprog_stats_t *out);

#endif /* SERPROG_H */

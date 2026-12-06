#include <zenoh.h>

#include <pthread.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef void (*zshim_sample_cb_t)(const uint8_t *data, size_t len, bool is_shm, void *user_ctx);

typedef struct zshim_query_reply_ctx zshim_query_reply_ctx_t;
typedef void (*zshim_query_cb_t)(
    const uint8_t *req_data,
    size_t req_len,
    zshim_query_reply_ctx_t *reply_ctx,
    void *user_ctx);

typedef void (*zshim_reply_cb_t)(const uint8_t *data, size_t len, void *user_ctx);

typedef struct zshim_session {
    z_owned_session_t session;
    z_owned_memory_layout_t shm_layout;
    z_owned_shm_provider_t shm_provider;
    bool has_shm;
    pthread_mutex_t shm_mtx;
} zshim_session_t;

typedef struct zshim_publisher {
    zshim_session_t *sess;
    z_owned_publisher_t pub;
} zshim_publisher_t;

typedef struct zshim_subscriber {
    z_owned_subscriber_t sub;
    zshim_sample_cb_t cb;
    void *user_ctx;
} zshim_subscriber_t;

typedef struct zshim_queryable {
    zshim_session_t *sess;
    z_owned_queryable_t handle;
    zshim_query_cb_t cb;
    void *user_ctx;
} zshim_queryable_t;

struct zshim_query_reply_ctx {
    zshim_session_t *sess;
    z_loaned_query_t *query;
};

static void make_bytes(
    zshim_session_t *sess,
    const uint8_t *data,
    size_t len,
    bool prefer_shm,
    z_owned_bytes_t *out) {
    bool used_shm = false;
    if (prefer_shm && sess && sess->has_shm && len > 0) {
        pthread_mutex_lock(&sess->shm_mtx);
        z_buf_layout_alloc_result_t res;
        z_shm_provider_alloc_gc_defrag(&res, z_loan(sess->shm_provider), len);
        if (res.status == ZC_BUF_LAYOUT_ALLOC_STATUS_OK) {
            memcpy(z_shm_mut_data_mut(z_loan_mut(res.buf)), data, len);
            z_bytes_from_shm_mut(out, z_move(res.buf));
            used_shm = true;
        }
        pthread_mutex_unlock(&sess->shm_mtx);
    }
    if (!used_shm) {
        z_bytes_copy_from_buf(out, data, len);
    }
}

static void on_sample_trampoline(z_loaned_sample_t *sample, void *ctx) {
    zshim_subscriber_t *s = (zshim_subscriber_t *)ctx;
    if (!s || !s->cb) return;

    const z_loaned_bytes_t *payload = z_sample_payload(sample);
    const z_loaned_shm_t *shm = NULL;
    if (z_bytes_as_loaned_shm(payload, &shm) == Z_OK && shm != NULL) {
        s->cb(z_shm_data(shm), z_shm_len(shm), true, s->user_ctx);
        return;
    }

    z_owned_slice_t slice;
    if (z_bytes_to_slice(payload, &slice) == Z_OK) {
        const z_loaned_slice_t *loaned = z_loan(slice);
        s->cb(z_slice_data(loaned), z_slice_len(loaned), false, s->user_ctx);
        z_drop(z_move(slice));
    }
}

static void on_query_trampoline(z_loaned_query_t *query, void *ctx) {
    zshim_queryable_t *q = (zshim_queryable_t *)ctx;
    if (!q || !q->cb) return;

    zshim_query_reply_ctx_t rctx;
    rctx.sess = q->sess;
    rctx.query = query;

    const z_loaned_bytes_t *payload = z_query_payload(query);
    if (!payload) {
        q->cb(NULL, 0, &rctx, q->user_ctx);
        return;
    }

    const z_loaned_shm_t *shm = NULL;
    if (z_bytes_as_loaned_shm(payload, &shm) == Z_OK && shm != NULL) {
        q->cb(z_shm_data(shm), z_shm_len(shm), &rctx, q->user_ctx);
        return;
    }

    z_owned_slice_t slice;
    if (z_bytes_to_slice(payload, &slice) == Z_OK) {
        const z_loaned_slice_t *loaned = z_loan(slice);
        q->cb(z_slice_data(loaned), z_slice_len(loaned), &rctx, q->user_ctx);
        z_drop(z_move(slice));
    } else {
        q->cb(NULL, 0, &rctx, q->user_ctx);
    }
}

zshim_session_t *zshim_open(const char *endpoint, bool listen_mode, size_t shm_pool_bytes) {
    zshim_session_t *s = (zshim_session_t *)calloc(1, sizeof(zshim_session_t));
    if (!s) return NULL;
    pthread_mutex_init(&s->shm_mtx, NULL);

    z_owned_config_t cfg;
    z_config_default(&cfg);
    zc_config_insert_json5(z_loan_mut(cfg), "mode", "\"peer\"");
    zc_config_insert_json5(z_loan_mut(cfg), "scouting/multicast/enabled", "false");
    zc_config_insert_json5(z_loan_mut(cfg), "transport/shared_memory/enabled", "true");

    if (endpoint && endpoint[0] != '\0') {
        char ep_json[512];
        snprintf(ep_json, sizeof(ep_json), "[\"%s\"]", endpoint);
        if (listen_mode) {
            zc_config_insert_json5(z_loan_mut(cfg), "listen/endpoints", ep_json);
        } else {
            zc_config_insert_json5(z_loan_mut(cfg), "connect/endpoints", ep_json);
        }
    }

    if (z_open(&s->session, z_move(cfg), NULL) < 0) {
        fprintf(stderr, "[zshim] z_open failed for %s\n", endpoint ? endpoint : "");
        pthread_mutex_destroy(&s->shm_mtx);
        free(s);
        return NULL;
    }

    if (shm_pool_bytes > 0) {
        z_alloc_alignment_t align = {3};
        if (z_memory_layout_new(&s->shm_layout, shm_pool_bytes, align) == Z_OK) {
            if (z_posix_shm_provider_with_layout_new(&s->shm_provider, z_loan(s->shm_layout)) == Z_OK) {
                s->has_shm = true;
            } else {
                z_drop(z_move(s->shm_layout));
            }
        }
    }
    return s;
}

void zshim_close(zshim_session_t *s) {
    if (!s) return;
    if (s->has_shm) {
        z_drop(z_move(s->shm_provider));
        z_drop(z_move(s->shm_layout));
        s->has_shm = false;
    }
    z_drop(z_move(s->session));
    pthread_mutex_destroy(&s->shm_mtx);
    free(s);
}

zshim_publisher_t *zshim_declare_publisher_ex(
    zshim_session_t *s,
    const char *key_expr,
    bool block_on_congestion) {
    if (!s || !key_expr) return NULL;
    zshim_publisher_t *p = (zshim_publisher_t *)calloc(1, sizeof(zshim_publisher_t));
    if (!p) return NULL;
    p->sess = s;

    z_view_keyexpr_t ke;
    if (z_view_keyexpr_from_str(&ke, key_expr) < 0) {
        fprintf(stderr, "[zshim] invalid publisher keyexpr: %s\n", key_expr);
        free(p);
        return NULL;
    }

    z_publisher_options_t opts;
    z_publisher_options_default(&opts);
    opts.congestion_control =
        block_on_congestion ? Z_CONGESTION_CONTROL_BLOCK : Z_CONGESTION_CONTROL_DROP;

    if (z_declare_publisher(z_loan(s->session), &p->pub, z_loan(ke), &opts) < 0) {
        fprintf(stderr, "[zshim] declare_publisher failed for %s\n", key_expr);
        free(p);
        return NULL;
    }
    return p;
}

zshim_publisher_t *zshim_declare_publisher(zshim_session_t *s, const char *key_expr) {
    return zshim_declare_publisher_ex(s, key_expr, false);
}

bool zshim_publish(zshim_publisher_t *p, const uint8_t *data, size_t len, bool prefer_shm) {
    if (!p || !p->sess) return false;
    z_owned_bytes_t payload;
    make_bytes(p->sess, data, len, prefer_shm, &payload);
    return z_publisher_put(z_loan(p->pub), z_move(payload), NULL) == Z_OK;
}

void zshim_undeclare_publisher(zshim_publisher_t *p) {
    if (!p) return;
    z_drop(z_move(p->pub));
    free(p);
}

zshim_subscriber_t *zshim_declare_subscriber(
    zshim_session_t *s,
    const char *key_expr,
    zshim_sample_cb_t cb,
    void *user_ctx) {
    if (!s || !key_expr || !cb) return NULL;
    zshim_subscriber_t *sub = (zshim_subscriber_t *)calloc(1, sizeof(zshim_subscriber_t));
    if (!sub) return NULL;
    sub->cb = cb;
    sub->user_ctx = user_ctx;

    z_owned_closure_sample_t closure;
    z_closure(&closure, on_sample_trampoline, NULL, sub);

    z_view_keyexpr_t ke;
    if (z_view_keyexpr_from_str(&ke, key_expr) < 0) {
        fprintf(stderr, "[zshim] invalid subscriber keyexpr: %s\n", key_expr);
        free(sub);
        return NULL;
    }
    if (z_declare_subscriber(z_loan(s->session), &sub->sub, z_loan(ke), z_move(closure), NULL) < 0) {
        fprintf(stderr, "[zshim] declare_subscriber failed for %s\n", key_expr);
        free(sub);
        return NULL;
    }
    return sub;
}

void zshim_undeclare_subscriber(zshim_subscriber_t *sub) {
    if (!sub) return;
    z_drop(z_move(sub->sub));
    free(sub);
}

zshim_queryable_t *zshim_declare_queryable(
    zshim_session_t *s,
    const char *key_expr,
    zshim_query_cb_t cb,
    void *user_ctx) {
    if (!s || !key_expr || !cb) return NULL;
    zshim_queryable_t *q = (zshim_queryable_t *)calloc(1, sizeof(zshim_queryable_t));
    if (!q) return NULL;
    q->sess = s;
    q->cb = cb;
    q->user_ctx = user_ctx;

    z_owned_closure_query_t closure;
    z_closure(&closure, on_query_trampoline, NULL, q);

    z_view_keyexpr_t ke;
    if (z_view_keyexpr_from_str(&ke, key_expr) < 0) {
        fprintf(stderr, "[zshim] invalid queryable keyexpr: %s\n", key_expr);
        free(q);
        return NULL;
    }

    z_queryable_options_t opts;
    z_queryable_options_default(&opts);
    opts.complete = true;

    if (z_declare_queryable(z_loan(s->session), &q->handle, z_loan(ke), z_move(closure), &opts) < 0) {
        fprintf(stderr, "[zshim] declare_queryable failed for %s\n", key_expr);
        free(q);
        return NULL;
    }
    return q;
}

bool zshim_query_reply(
    zshim_query_reply_ctx_t *reply_ctx,
    const uint8_t *data,
    size_t len,
    bool prefer_shm) {
    if (!reply_ctx || !reply_ctx->query) return false;
    z_owned_bytes_t rep_bytes;
    make_bytes(reply_ctx->sess, data, len, prefer_shm && len >= 4096u, &rep_bytes);
    const z_loaned_keyexpr_t *reply_key = z_query_keyexpr(reply_ctx->query);
    z_query_reply_options_t ropts;
    z_query_reply_options_default(&ropts);
    return z_query_reply(reply_ctx->query, reply_key, z_move(rep_bytes), &ropts) == Z_OK;
}

void zshim_undeclare_queryable(zshim_queryable_t *q) {
    if (!q) return;
    z_drop(z_move(q->handle));
    free(q);
}

bool zshim_get(
    zshim_session_t *s,
    const char *key_expr,
    const uint8_t *req_data,
    size_t req_len,
    uint64_t timeout_ms,
    zshim_reply_cb_t cb,
    void *user_ctx) {
    if (!s || !key_expr || !cb) return false;

    z_view_keyexpr_t ke;
    if (z_view_keyexpr_from_str(&ke, key_expr) < 0) {
        return false;
    }

    z_owned_fifo_handler_reply_t handler;
    z_owned_closure_reply_t closure;
    z_fifo_channel_reply_new(&closure, &handler, 16);

    z_get_options_t opts;
    z_get_options_default(&opts);
    opts.timeout_ms = timeout_ms;
    opts.consolidation = z_query_consolidation_none();

    z_owned_bytes_t payload;
    if (req_data && req_len > 0) {
        z_bytes_copy_from_buf(&payload, req_data, req_len);
        opts.payload = z_move(payload);
    }

    if (z_get(z_loan(s->session), z_loan(ke), "", z_move(closure), &opts) < 0) {
        z_drop(z_move(handler));
        return false;
    }

    bool got_any = false;
    z_owned_reply_t reply;
    while (z_recv(z_loan(handler), &reply) == Z_OK) {
        if (z_reply_is_ok(z_loan(reply))) {
            const z_loaned_sample_t *sample = z_reply_ok(z_loan(reply));
            const z_loaned_bytes_t *rep_payload = z_sample_payload(sample);
            const z_loaned_shm_t *shm = NULL;
            if (z_bytes_as_loaned_shm(rep_payload, &shm) == Z_OK && shm != NULL) {
                cb(z_shm_data(shm), z_shm_len(shm), user_ctx);
                got_any = true;
            } else {
                z_owned_slice_t slice;
                if (z_bytes_to_slice(rep_payload, &slice) == Z_OK) {
                    const z_loaned_slice_t *loaned = z_loan(slice);
                    cb(z_slice_data(loaned), z_slice_len(loaned), user_ctx);
                    z_drop(z_move(slice));
                    got_any = true;
                }
            }
        }
        z_drop(z_move(reply));
    }

    z_drop(z_move(handler));
    return got_any;
}

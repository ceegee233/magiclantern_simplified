/* Lossless raw compression */

#ifndef _lossless_h_
#define _lossless_h_

/* to be called before anything else; 1 = success */
int lossless_init();

/* returns output size if successful, negative on error */
int lossless_compress_raw(struct raw_info * raw_info, struct memSuite * output_memsuite);

/* compress a rectangle cropped from a source buffer */
/* similar to edmac_copy_rectangle */
int lossless_compress_raw_rectangle(
    struct memSuite * dst_suite, void * src,
    int src_width, int src_x, int src_y,
    int width, int height
);

/* Rows the input EDMAC reads past the bottom of the rectangle, to push the last
 * real ones through the DIGIC 4 pipeline ahead of the encoder. Zero elsewhere.
 * Callers that own the source buffer must keep that much readable after it. */
int lossless_input_overread_rows(void);

/* Largest width at or below `width` the encoder can render without shear.
 * Identity except on DIGIC 4, which needs width = 4 (mod 8) so the RD1 row
 * length that cancels the SNDPAS advance is a whole even byte count. */
int lossless_encodable_width(int width);

/* Map a LiveView 14-bit level onto the level the encoder emits, for RAWI
 * metadata. Identity except on DIGIC 4, whose input stage subtracts the optical
 * black, applies a per-Bayer gain and re-pedestals, so levels move affinely.
 * `black_in` is the LiveView black the mapping is measured against. */
int lossless_d4_map_level(int level, int black_in);

/* Bit depth the encode should attenuate to, 8..14. Only meaningful on DIGIC 4,
 * where reduced depths are reached through the encoder's OBWB gain stage. */
void lossless_d4_set_target_bpp(int bpp);

int lossless_decompress_raw(
    struct memSuite * src, void * dst,
    int width, int height,
    int output_bpp
);

/* --- ML600D-CR203 native-completion diagnostics (600D 1.0.2 only) ---
 * Aggregate counters and log2-microsecond latency histograms; no behavioural
 * change. Sample the in-flight compression-job backlog from the caller side
 * (mlv_lite) and dump the full table at record stop.
 *
 * Modules compile camera-independently, so these are compiled everywhere but
 * are runtime-gated to 600D 1.0.2 inside lossless.c (no-ops elsewhere). */
void lossless_diag_note_backlog(int pending_jobs);
void lossless_diag_dump(void);

/* --- ML600D-CR203-FIX01: observable diagnostic export ---
 * lossless_diag_export() runs the dump and reports its outcome
 * (-1 not armed / 0 FIO failed / 1 written). lossless_diag_note_stop() is the
 * cheap counter the compress_task stop branch keeps (no printf/FIO in that
 * 4 KB task). Accessors feed on-screen confirmations. */
int  lossless_diag_armed(void);
int  lossless_diag_export(void);
void lossless_diag_note_stop(void);
uint32_t lossless_diag_attempts(void);
uint32_t lossless_diag_stop_msgs(void);
int  lossless_diag_route(void);          /* FIX02: 1-4 route used, 0 = all failed */
const char* lossless_diag_route_desc(void);
FILE* lossless_diag_open_append(void);   /* FIX04: proven-route append handle for extra blocks */
void  lossless_diag_close_append(FILE*);

#endif

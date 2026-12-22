/* this is included directly in bench.c */

/* for 5D3, the location of the benchmark file is important;
 * if we put it in root, it will benchmark the ML card;
 * if we put it in DCIM, it will benchmark the card selected in Canon menu, which is what we want.
 */
#define CARD_BENCHMARK_FILE "DCIM/bench.tmp"

static void card_benchmark_wr(uint32_t bufsize, int K, int N, int test_length)
{
    int x = 0;
    static int y = 80;
    if (K == 1)
        y = 80;

    FIO_RemoveFile(CARD_BENCHMARK_FILE);
    msleep(2000);
    uint32_t filesize = 1024; // MB
    uint32_t max_loops = (filesize * 1024 * 1024) / bufsize; // full filesize only written if max_loops hit
    FILE *f = FIO_CreateFile(CARD_BENCHMARK_FILE);

    if (f == NULL)
        return;

    uint32_t n;
    uint32_t bytes_written = 0;
    int t0 = get_ms_clock();
    for (n = 1; n <= max_loops; n++)
    {
        uint32_t start = 0x50000000;
        bmp_printf(FONT_LARGE, 0, 0, "[%d/%d] Writing: %d/100 (buf=%dK)... ",
                   K, N, n * 100 / max_loops, bufsize/1024);
        bytes_written += FIO_WriteFile(f, (const void *) start, bufsize);

        // run until max_loops, or we go over requested time,
        // whichever happens first
        if (get_ms_clock() - t0 > test_length)
        {
            break;
        }
    }
    FIO_CloseFile(f);
    int write_time = get_ms_clock() - t0;

    if (write_time == 0)
    { // some impossible error occured
        FIO_RemoveFile(CARD_BENCHMARK_FILE);
        return;
    }

    uint32_t bytes_per_ms = bytes_written / write_time;
    int buf_size_kb = bufsize / 1024;
    // The following weird x10 stuff is because Canon printf is buggy regarding
    // e.g. %02d formatting and will accumulate more than 9 into a single digit.
    // So you get stuff like 10.f5 MB/s printed.
    int MB_per_s_x10 = (bytes_per_ms * 1000 * 10) / (1024 * 1024);
    bmp_printf(FONT_MONO_20, x, y += 20, "Write speed (buffer=%dk):\t %d.%d MB/s\n",
               buf_size_kb, MB_per_s_x10 / 10, MB_per_s_x10 % 10);
    DryosDebugMsg(0, 15, "Write speed (buffer=%dk):\t %d.%d MB/s",
               buf_size_kb, MB_per_s_x10 / 10, MB_per_s_x10 % 10);

    msleep(2000);

    void *buf = fio_malloc(bufsize);
    if (buf)
    {
        FILE *f = FIO_OpenFile(CARD_BENCHMARK_FILE, O_RDONLY | O_SYNC);
        // The write run above may not finish the full size in the time limit.
        // Ensure we don't try to read more than exists.
        FIO_GetFileSize(CARD_BENCHMARK_FILE, &filesize);
        max_loops = filesize / bufsize; // full filesize only read if max_loops hit
        int t0 = get_ms_clock();
        uint32_t n;
        uint32_t bytes_read = 0;
        for (n = 1; n <= max_loops; n++)
        {
            bmp_printf(FONT_LARGE, 0, 0, "[%d/%d] Reading: %d/100 (buf=%dK)... ",
                       K, N, n * 100 / max_loops, bufsize/1024);
            bytes_read += FIO_ReadFile(f, UNCACHEABLE(buf), bufsize);

            // run until max_loops, or we go over requested time,
            // whichever happens first
            if (get_ms_clock() - t0 > test_length)
            {
                break;
            }
        }
        int read_time = get_ms_clock() - t0;

        FIO_CloseFile(f);
        fio_free(buf);
        uint32_t bytes_per_ms = 0;
        if (read_time > 0)
        {
            bytes_per_ms = bytes_read / read_time;
            int buf_size_kb = bufsize / 1024;
            int MB_per_s_x10 = (bytes_per_ms * 1000 * 10) / (1024 * 1024);
            bmp_printf(FONT_MONO_20, x, y += 20, "Read speed  (buffer=%dk):\t %d.%d MB/s\n",
                       buf_size_kb, MB_per_s_x10 / 10, MB_per_s_x10 % 10);
            DryosDebugMsg(0, 15, "Read speed (buffer=%dk):\t %d.%d MB/s",
                       buf_size_kb, MB_per_s_x10 / 10, MB_per_s_x10 % 10);
        }
    }
    else
    {
        bmp_printf(FONT_MONO_20, x, y += 20, "malloc error: buffer=%d\n", bufsize);
    }

    FIO_RemoveFile(CARD_BENCHMARK_FILE);
    msleep(2000);
}

static char* print_benchmark_header()
{
    bmp_printf(FONT_MONO_20, 0, 40, "ML %s, %s", build_version, build_id); // this includes camera name

    static char mode[100];
    snprintf(mode, sizeof(mode),
        "Mode: %s %s, Global Draw: %s",
        get_video_mode_name(1), get_display_device_name(),
        get_global_draw() ? "ON" : "OFF"
    );

    bmp_printf(FONT_MONO_20, 0, 60, mode);
    return mode;
}

static void card_benchmark_run(int full_test)
{
    if (!lv)
    {
        /* run the benchmark in either LV on PLAY mode */
        /* (photo mode is not very interesting) */
        enter_play_mode();
    }

    NotifyBox(2000, "%s Card benchmark (1 GB)...", get_shooting_card()->type);
    msleep(3000);
    canon_gui_disable_front_buffer();
    clrscr();

    print_benchmark_header();

    struct card_info *card = get_shooting_card();
    if (card->maker && card->model)
    {
        bmp_printf(FONT_MONO_20, 0, 80, "%s %s %s", card->type, card->maker, card->model);
    }

    card_benchmark_wr(16*1024*1024, 1, full_test ? 8 : 2, 5000);  /* warm-up test */
    card_benchmark_wr(16*1024*1024, 2, full_test ? 8 : 2, 5000);
    
    if (full_test)
    {
        card_benchmark_wr(16000000,     3, 8, 5000);
        card_benchmark_wr(4*1024*1024,  4, 8, 5000);
        card_benchmark_wr(4000000,      5, 8, 5000);
        card_benchmark_wr(2*1024*1024,  6, 8, 5000);
        card_benchmark_wr(2000000,      7, 8, 5000);
        card_benchmark_wr(128*1024,     8, 8, 5000);
    }
    bmp_fill(COLOR_BLACK, 0, 0, 720, font_large.height);
    bmp_printf(FONT_LARGE, 0, 0, "Benchmark complete.");
    take_screenshot("bench%d.bmp", SCREENSHOT_BMP);
    msleep(3000);
    canon_gui_enable_front_buffer(0);
}

static void card_benchmark_task_quick()
{
    card_benchmark_run(0);
}

static void card_benchmark_task_full()
{
    card_benchmark_run(1);
}

/* ---------------------------------------------------------------------------
 * WaveSoft-style SD benchmark — RECONSTRUCTION (ML600D-SDOC03-BENCH).
 *
 * WaveSoft's harness code was never committed; the methodology survives only as
 * the comment in pr292 src/sd_overclock.c (lines 37-40):
 *
 *   "Measured on 600D 1.0.2 (16 MB file, 2 MB chunks, interleaved):
 *     48 MHz  read 755 ms / write 802 ms
 *     96 MHz  read 397 ms / write 384 ms   (1.90x / 2.08x, byte-exact)"
 *
 * The 41.7 MB/s figure quoted across the research = 16,000,000 / 384 ms (write),
 * i.e. a DECIMAL 16 MB file. This reconstructs that methodology so the 41.7 MB/s
 * class can be compared, under identical card + clock conditions, against the ML
 * card bench above (1 GB file / 16 MB chunks / sequential write-then-read phases,
 * which is where the ~34 MB/s operator measurements come from). The harness
 * differences — chunk size (2 MB vs 16 MB), file size (16 MB vs 1 GB) and
 * pattern (interleaved W/R cycles vs separated phases) — are the prime suspects
 * for the gap; this tool lets the operator isolate them.
 *
 * Interpretation notes (documented assumptions, not WaveSoft-confirmed):
 *   - "interleaved" is realised as alternating write-then-read cycles over
 *     WAVREF_REPS reps (W,R,W,R,...) so card-internal state drift is averaged.
 *   - byte convention: decimal 10^6 (file 16,000,000 B, chunk 2,000,000 B ->
 *     8 clean chunks). MB/s reported decimal; MiB/s also shown for direct
 *     comparison with the ML bench (which reports MiB/s).
 *   - primary comparable output is the per-phase MILLISECONDS (WaveSoft reported
 *     ms, e.g. "read 397 ms / write 384 ms").
 * ------------------------------------------------------------------------ */
#define WAVREF_FILE_BYTES   16000000u        /* 16 MB decimal (matches 41.7 = 16e6/384ms) */
#define WAVREF_CHUNK_BYTES   2000000u        /* 2 MB decimal -> 8 clean chunks */
#define WAVREF_REPS                3         /* interleaved W/R cycles */
#define WAVREF_FILE  "DCIM/waveref.tmp"

static void waveref_bench()
{
    if (!lv)
        enter_play_mode();

    NotifyBox(2000, "WaveSoft-style SD bench (16MB/2MB)...", get_shooting_card()->type);
    msleep(2000);
    canon_gui_disable_front_buffer();
    clrscr();
    print_benchmark_header();

    struct card_info *card = get_shooting_card();
    if (card->maker && card->model)
        bmp_printf(FONT_MONO_20, 0, 80, "%s %s %s", card->type, card->maker, card->model);

    bmp_printf(FONT_MONO_20, 0, 100,
        "Reconstruction: %u B file, %u B chunks, %d interleaved reps",
        WAVREF_FILE_BYTES, WAVREF_CHUNK_BYTES, WAVREF_REPS);

    const int nchunks = (int)(WAVREF_FILE_BYTES / WAVREF_CHUNK_BYTES);   /* 8 */
    void *buf = fio_malloc(WAVREF_CHUNK_BYTES);
    if (!buf)
    {
        bmp_printf(FONT_MONO_20, 0, 140, "malloc error (%u B)", WAVREF_CHUNK_BYTES);
        canon_gui_enable_front_buffer(0);
        return;
    }

    int64_t tot_w = 0, tot_r = 0;
    int reps_done = 0;
    for (int rep = 0; rep < WAVREF_REPS; rep++)
    {
        FIO_RemoveFile(WAVREF_FILE);
        msleep(500);

        /* --- write phase: 16 MB file in 2 MB chunks --- */
        FILE *f = FIO_CreateFile(WAVREF_FILE);
        if (!f)
        {
            bmp_printf(FONT_MONO_20, 0, 120 + rep*20, "rep %d: create failed", rep+1);
            break;
        }
        int t0 = get_ms_clock();
        for (int c = 0; c < nchunks; c++)
            FIO_WriteFile(f, buf, WAVREF_CHUNK_BYTES);
        FIO_CloseFile(f);
        int wms = get_ms_clock() - t0;

        /* --- read phase: read the file back in 2 MB chunks --- */
        f = FIO_OpenFile(WAVREF_FILE, O_RDONLY | O_SYNC);
        if (!f)
        {
            bmp_printf(FONT_MONO_20, 0, 120 + rep*20, "rep %d: open failed", rep+1);
            break;
        }
        int t1 = get_ms_clock();
        for (int c = 0; c < nchunks; c++)
            FIO_ReadFile(f, UNCACHEABLE(buf), WAVREF_CHUNK_BYTES);
        int rms = get_ms_clock() - t1;
        FIO_CloseFile(f);

        tot_w += wms; tot_r += rms; reps_done++;

        /* speed_x10 = bytes * 10 / (ms * 1000)  ->  decimal MB/s with 1 decimal */
        uint32_t w_x10 = wms > 0 ? (uint32_t)((uint64_t)WAVREF_FILE_BYTES * 10 / ((uint64_t)wms * 1000)) : 0;
        uint32_t r_x10 = rms > 0 ? (uint32_t)((uint64_t)WAVREF_FILE_BYTES * 10 / ((uint64_t)rms * 1000)) : 0;
        bmp_printf(FONT_MONO_20, 0, 120 + rep*20,
            "rep %d: write %4d ms (%2u.%u MB/s)  read %4d ms (%2u.%u MB/s)",
            rep+1, wms, w_x10/10, w_x10%10, rms, r_x10/10, r_x10%10);
    }

    fio_free(buf);
    FIO_RemoveFile(WAVREF_FILE);

    if (reps_done > 0)
    {
        int64_t aw = tot_w / reps_done, ar = tot_r / reps_done;
        uint32_t w_x10 = aw > 0 ? (uint32_t)((uint64_t)WAVREF_FILE_BYTES * 10 / (aw * 1000)) : 0;
        uint32_t r_x10 = ar > 0 ? (uint32_t)((uint64_t)WAVREF_FILE_BYTES * 10 / (ar * 1000)) : 0;
        bmp_printf(FONT_MONO_20, 0, 200,
            "MEAN (%d reps): write %lld ms (%u.%u MB/s)  read %lld ms (%u.%u MB/s)",
            reps_done, (long long)aw, w_x10/10, w_x10%10, (long long)ar, r_x10/10, r_x10%10);
        bmp_printf(FONT_MONO_20, 0, 220,
            "WaveSoft ref @96MHz: read 397 ms / write 384 ms (41.7 MB/s class)");
    }

    bmp_fill(COLOR_BLACK, 0, 0, 720, font_large.height);
    bmp_printf(FONT_LARGE, 0, 0, "Benchmark complete.");
    take_screenshot("waveref%d.bmp", SCREENSHOT_BMP);
    msleep(3000);
    canon_gui_enable_front_buffer(0);
}

static void waveref_bench_task()
{
    waveref_bench();
}

static struct msg_queue * twocard_mq = 0;
static volatile int twocard_bufsize = 0;
static volatile int twocard_done = 0;

static void twocard_write_task(char* filename)
{
    int bufsize = twocard_bufsize;
    int t0 = get_ms_clock();
    int cf = filename[0] == 'A';
    int msg;
    int filesize = 0;
    FILE* f = FIO_CreateFile(filename);
    if (f)
    {
        while (msg_queue_receive(twocard_mq, (struct event **) &msg, 1000) == 0)
        {
            uint32_t start = 0x50000000;
            bmp_printf(FONT_MONO_20, 0, cf*20, "[%s] Writing chunk %d [total=%d MB] (buf=%dK)... ", cf ? "CF" : "SD", msg, filesize, bufsize/1024);
            int r = FIO_WriteFile( f, (const void *) start, bufsize );
            if (r != bufsize)
                break; // card full?
            filesize += bufsize / 1024 / 1024;
        }
        FIO_CloseFile(f);
        FIO_RemoveFile(filename);
        int t1 = get_ms_clock() - 1000;
        int speed = filesize * 1000 * 10 / (t1 - t0);
        bmp_printf(FONT_MONO_20, 0, 120+cf*20, "[%s] Write speed (buffer=%dk):\t %d.%d MB/s\n", cf ? "CF" : "SD", bufsize/1024, speed/10, speed % 10);
    }
    twocard_done++;
}

static void twocard_benchmark_task()
{
    msleep(1000);

    if (!lv)
    {
        enter_play_mode();
    }

    canon_gui_disable_front_buffer();
    clrscr();
    print_benchmark_header();

    struct card_info *card = get_shooting_card();
    if (card->maker && card->model)
    {
        bmp_printf(FONT_MONO_20, 0, 80, "%s %s %s", card->type, card->maker, card->model);
    }

    uint32_t bufsize = 32*1024*1024;

    msleep(2000);
    uint32_t filesize = 2048; // MB
    uint32_t n = filesize * 1024 * 1024 / bufsize;
    twocard_bufsize = bufsize;

    for (uint32_t i = 0; i < n; i++)
        msg_queue_post(twocard_mq, i);

    twocard_done = 0;
    task_create("twocard_cf", 0x1d, 0x2000, twocard_write_task, "A:/bench.tmp");
    task_create("twocard_sd", 0x1d, 0x2000, twocard_write_task, "B:/bench.tmp");

    while (twocard_done < 2) msleep(100);

    take_screenshot("bench%d.bmp", SCREENSHOT_BMP);
    msleep(3000);
    canon_gui_enable_front_buffer(0);
}

static void card_bufsize_benchmark_task()
{
    msleep(1000);

    if (!lv)
    {
        enter_play_mode();
    }

    canon_gui_disable_front_buffer();
    clrscr();

    int x = 0;
    int y = 100;

    FILE* log = FIO_CreateFile("bench.log");
    if (!log)
        goto cleanup;

    my_fprintf(log, "Buffer size experiment\n");
    my_fprintf(log, "ML %s, %s\n", build_version, build_id); // this includes camera name
    char* mode = print_benchmark_header();
    my_fprintf(log, "%s\n", mode);

    struct card_info *card = get_shooting_card();
    if (card->maker && card->model)
    {
        my_fprintf(log, "%s %s %s", card->type, card->maker, card->model);
    }

    while(1)
    {
        /* random buffer size between 1K and 32M, with 1K increments */
        uint32_t bufsize = ((rand() % 32768) + 1) * 1024;

        msleep(1000);
        uint32_t filesize = 256; // MB
        uint32_t n = filesize * 1024 * 1024 / bufsize;

        FILE* f = FIO_CreateFile(CARD_BENCHMARK_FILE);
        if (!f)
            goto cleanup;

        int t0 = get_ms_clock();
        int total = 0;
        for (uint32_t i = 0; i < n; i++)
        {
            uint32_t start = 0x50000000;
            bmp_printf(FONT_LARGE, 0, 0, "Writing: %d/100 (buf=%dK)... ", i * 100 / n, bufsize/1024);
            uint32_t r = FIO_WriteFile( f, (const void *) start, bufsize );
            total += r;
            if (r != bufsize)
                break;
        }
        FIO_CloseFile(f);

        int t1 = get_ms_clock();
        int speed = total / 1024 * 1000 / 1024 * 10 / (t1 - t0);
        bmp_printf(FONT_MONO_20, x, y += 20, "Write speed (buffer=%dk):\t %d.%d MB/s\n", bufsize/1024, speed/10, speed % 10);
        if (y > 450)
            y = 100;

        my_fprintf(log, "%d %d\n", bufsize, speed);

    }
cleanup:
    if (log)
        FIO_CloseFile(log);
    canon_gui_enable_front_buffer(1);
}

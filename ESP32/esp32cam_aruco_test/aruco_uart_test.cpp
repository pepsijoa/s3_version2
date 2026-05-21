// ============================================================
//  aruco_uart_test.cpp  —  RPi ArUco 마커 감지 테스트 (단독 실행)
//
//  역할:
//    1. UART /dev/ttyAMA5 에서 raw JPEG 스트림 수신
//       (ESP32-CAM → node_signal 브리지 → RPi)
//    2. SOI(0xFFD8) / EOI(0xFFD9) 기준으로 JPEG 프레임 파싱
//    3. OpenCV ArUco로 마커 ID 감지
//    4. 감지된 ID + 타임스탬프를 stdout 로그로 출력
//
//  의존성 설치:
//    sudo apt install libopencv-dev libopencv-contrib-dev
//
//  빌드:
//    g++ -O2 -o aruco_uart_test aruco_uart_test.cpp \
//        $(pkg-config --cflags --libs opencv4)
//
//  실행:
//    ./aruco_uart_test              # 기본 포트 /dev/ttyAMA5
//    ./aruco_uart_test /dev/ttyAMA5
//
//  ArUco 마커 ID 규칙 (DICT_4X4_50):
//    ID=1  보행자 마커  → PED_EXTEND + CAR_RED
//    ID=2  응급 차량    → EMERGENCY
// ============================================================

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <csignal>
#include <cerrno>
#include <vector>
#include <string>

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#include <sys/select.h>

#include <opencv2/opencv.hpp>
#include <opencv2/aruco.hpp>

// ── 전역 실행 플래그 ──────────────────────────
static volatile bool g_running = true;

static void sig_handler(int) {
    g_running = false;
}

// ── UART 포트 열기 ────────────────────────────
// 921600 baud, 8N1, raw 모드, 비블로킹
static int uart_open(const char* port) {
    int fd = open(port, O_RDONLY | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) {
        fprintf(stderr, "[UART] open(%s) 실패: %s\n", port, strerror(errno));
        return -1;
    }

    struct termios tty;
    if (tcgetattr(fd, &tty) != 0) {
        fprintf(stderr, "[UART] tcgetattr 실패: %s\n", strerror(errno));
        close(fd);
        return -1;
    }

    cfsetispeed(&tty, B921600);
    cfsetospeed(&tty, B921600);

    tty.c_cflag &= ~PARENB;          // 패리티 없음
    tty.c_cflag &= ~CSTOPB;          // 스톱비트 1
    tty.c_cflag &= ~CSIZE;
    tty.c_cflag |= CS8;              // 데이터비트 8
    tty.c_cflag &= ~CRTSCTS;         // HW 흐름 제어 없음
    tty.c_cflag |= CREAD | CLOCAL;

    tty.c_lflag &= ~(ICANON | ECHO | ECHOE | ISIG);  // raw 입력
    tty.c_iflag &= ~(IXON | IXOFF | IXANY);           // SW 흐름 제어 없음
    tty.c_iflag &= ~(IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL);
    tty.c_oflag &= ~OPOST;

    tty.c_cc[VMIN]  = 0;
    tty.c_cc[VTIME] = 0;

    if (tcsetattr(fd, TCSANOW, &tty) != 0) {
        fprintf(stderr, "[UART] tcsetattr 실패: %s\n", strerror(errno));
        close(fd);
        return -1;
    }

    tcflush(fd, TCIFLUSH);
    return fd;
}

// ── HH:MM:SS.mmm 타임스탬프 출력 ─────────────
static void print_ts(void) {
    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    struct tm* t = localtime(&ts.tv_sec);
    printf("[%02d:%02d:%02d.%03ld] ",
           t->tm_hour, t->tm_min, t->tm_sec,
           ts.tv_nsec / 1000000L);
}

// ── ArUco 감지 및 로그 출력 ───────────────────
static void detect_and_log(const std::vector<uint8_t>& jpeg, int frame_no) {
    // JPEG → 그레이스케일 Mat
    cv::Mat buf(1, (int)jpeg.size(), CV_8UC1,
                const_cast<uint8_t*>(jpeg.data()));
    cv::Mat img = cv::imdecode(buf, cv::IMREAD_GRAYSCALE);
    if (img.empty()) {
        print_ts();
        printf("FRAME %d: JPEG 디코드 실패 (%zu bytes)\n",
               frame_no, jpeg.size());
        return;
    }

    // ArUco 감지 (OpenCV 4.7+ API)
    cv::aruco::Dictionary dict =
        cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50);
    cv::aruco::DetectorParameters params;
    cv::aruco::ArucoDetector detector(dict, params);

    std::vector<std::vector<cv::Point2f>> corners;
    std::vector<int> ids;
    std::vector<std::vector<cv::Point2f>> rejected;
    detector.detectMarkers(img, corners, ids, rejected);

    if (ids.empty()) {
        // 마커 없음 — 10프레임마다 alive 출력
        if (frame_no % 10 == 0) {
            print_ts();
            printf("frame=%d  no marker  (%dx%d)\n",
                   frame_no, img.cols, img.rows);
            fflush(stdout);
        }
    } else {
        for (int id : ids) {
            print_ts();
            printf("★ ARUCO DETECTED  ID=%-3d  frame=%d  size=%dx%d\n",
                   id, frame_no, img.cols, img.rows);
            // 시나리오 매핑 출력
            if      (id == 1) printf("         → 시나리오 2/3: 보행자 (PED_EXTEND + CAR_RED)\n");
            else if (id == 2) printf("         → 시나리오 4  : 응급 차량 (EMERGENCY)\n");
            else               printf("         → 알 수 없는 마커 ID\n");
            fflush(stdout);
        }
    }
}

// ── 메인 ─────────────────────────────────────
int main(int argc, char* argv[]) {
    signal(SIGINT,  sig_handler);
    signal(SIGTERM, sig_handler);

    const char* port = (argc > 1) ? argv[1] : "/dev/ttyAMA5";

    printf("=== RPi ArUco 마커 감지 테스트 ===\n");
    printf("포트  : %s @ 921600 baud\n", port);
    printf("경로  : ESP32-CAM → node_signal 브리지 → RPi\n");
    printf("마커  : DICT_4X4_50  (ID=1 보행자 / ID=2 응급차)\n");
    printf("종료  : Ctrl+C\n");
    printf("=================================\n\n");

    int fd = uart_open(port);
    if (fd < 0) {
        fprintf(stderr, "포트 열기 실패. 포트 이름을 확인하세요.\n"
                        "  예) ./aruco_uart_test /dev/ttyAMA5\n");
        return 1;
    }
    printf("[UART] 포트 열림: %s\n\n", port);

    std::vector<uint8_t> buf;
    buf.reserve(32 * 1024);  // 32KB 예약 (QVGA JPEG ≈ 8KB)

    uint8_t   chunk[4096];
    int       frame_count  = 0;
    size_t    bytes_total  = 0;

    while (g_running) {
        // select로 50ms 타임아웃 폴링
        fd_set fds;
        FD_ZERO(&fds);
        FD_SET(fd, &fds);
        struct timeval tv = {0, 50000};  // 50ms

        int ret = select(fd + 1, &fds, nullptr, nullptr, &tv);
        if (ret < 0) {
            if (errno == EINTR) continue;
            perror("[UART] select");
            break;
        }
        if (ret == 0) continue;

        ssize_t n = read(fd, chunk, sizeof(chunk));
        if (n <= 0) continue;

        buf.insert(buf.end(), chunk, chunk + n);
        bytes_total += (size_t)n;

        // ── JPEG SOI(0xFFD8) ~ EOI(0xFFD9) 파싱 루프 ──
        while (true) {
            // SOI 탐색
            size_t soi = std::string::npos;
            for (size_t i = 0; i + 1 < buf.size(); ++i) {
                if (buf[i] == 0xFF && buf[i+1] == 0xD8) { soi = i; break; }
            }
            if (soi == std::string::npos) {
                buf.clear();
                break;
            }

            // EOI 탐색 (SOI+2 이후부터)
            size_t eoi = std::string::npos;
            for (size_t i = soi + 2; i + 1 < buf.size(); ++i) {
                if (buf[i] == 0xFF && buf[i+1] == 0xD9) { eoi = i; break; }
            }
            if (eoi == std::string::npos) {
                // EOI 아직 미도착 — SOI 앞 데이터만 버림
                if (soi > 0) buf.erase(buf.begin(), buf.begin() + (ptrdiff_t)soi);
                break;
            }

            // 완성된 JPEG 프레임 추출
            std::vector<uint8_t> jpeg(buf.begin() + (ptrdiff_t)soi,
                                      buf.begin() + (ptrdiff_t)(eoi + 2));
            buf.erase(buf.begin(), buf.begin() + (ptrdiff_t)(eoi + 2));

            frame_count++;
            detect_and_log(jpeg, frame_count);
        }
    }

    close(fd);
    printf("\n=== 종료 ===  총 %d 프레임  /  %zu bytes 수신\n",
           frame_count, bytes_total);
    return 0;
}

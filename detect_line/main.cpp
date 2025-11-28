#include <fstream>
#include <string>
#include <unistd.h>
#include <fcntl.h>
#include <termios.h>
#include <opencv2/opencv.hpp>
using namespace cv;
using namespace std;

int OpenUART(const char* device, int baudrate)
{
    int fd = open(device, O_RDWR | O_NOCTTY | O_SYNC);
    if (fd < 0)
    {
        perror("open");
        return -1;
    }

    struct termios tty{};
    if (tcgetattr(fd, &tty) != 0)
    {
        perror("tcgetattr");
        return -1;
    }

    cfsetospeed(&tty, baudrate);
    cfsetispeed(&tty, baudrate);

    tty.c_cflag = (tty.c_cflag & ~CSIZE) | CS8; // 8-bit
    tty.c_iflag &= ~IGNBRK;
    tty.c_lflag = 0;
    tty.c_oflag = 0;
    tty.c_cc[VMIN]  = 0;
    tty.c_cc[VTIME] = 5;
    tty.c_iflag &= ~(IXON | IXOFF | IXANY);
    tty.c_cflag |= (CLOCAL | CREAD);
    tty.c_cflag &= ~(PARENB | PARODD);
    tty.c_cflag &= ~CSTOPB;
    tty.c_cflag &= ~CRTSCTS;

    if (tcsetattr(fd, TCSANOW, &tty) != 0)
    {
        perror("tcsetattr");
        return -1;
    }

    return fd;
}

void SendMotorSpeed(int fd, int left, int right)
{
    char buffer[50];
    snprintf(buffer, sizeof(buffer), "<L,%d><R,%d>\r\n", left, right);
    write(fd, buffer, strlen(buffer));
}

//Receive desired speed from master-stm32f446re
int ReceiveDesiredSpeed(int fd)
{
    char buf[100];
    int n = read(fd, buf, sizeof(buf) - 1);
    if (n > 0)
    {
        buf[n] = '\0';
        string s(buf);
        //STM32 send: <S,[speed value]>
        size_t start = s.find("<S,");
        size_t end   = s.find(">", start);
        if (start != string::npos && end != string::npos)
        {
            string num = s.substr(start + 3, end - (start + 3));
            try
            {
                return stoi(num);
            } catch (...)
            {
                return -1;
            }
        }
    }
    return -1;
}

int main()
{
    int uart_fd = OpenUART("/dev/serial0", 115200);
    if (uart_fd == -1)
        return -1;

    //cout << cv::getBuildInformation() << endl;
    //VideoCapture cap(0);
    VideoCapture cap("/home/tanvietvo/Downloads/line.mp4");  // Mở webcam laptop (video0)

    if (!cap.isOpened()) {
        cerr << "Cannot open camera!" << endl;
        return -1;
    }

    Mat frame, gray, binary;
    int desiredSpeed = (2.0f * 3.14159265f) * 50 /100; //received from master
    double kp = 0.3;

    while (true)
    {
        int receivedSpeed = ReceiveDesiredSpeed(uart_fd);
        if (receivedSpeed != -1)
        {
            desiredSpeed = receivedSpeed;
            cout << "Desired speed = " << desiredSpeed << " rad/s" << endl;
        }

        cap >> frame;
        if (frame.empty())
        {
            cerr << "Frame is empty!" << endl;
            break;
        }

        // Resize (tuỳ chọn): giảm kích thước để xử lý nhanh hơn
        resize(frame, frame, Size(320, 240));

        // 1. Chuyển sang ảnh xám
        cvtColor(frame, gray, COLOR_BGR2GRAY);

        // 2. Threshold để biến line đen thành trắng (foreground)
        threshold(gray, binary, 100, 255, THRESH_BINARY_INV);

        // 3. Tính tâm line (dựa vào moments)
        Moments m = moments(binary, true);
        if (m.m00 > 0) {
            int cx = int(m.m10 / m.m00);  // tâm theo trục X
            int cy = int(m.m01 / m.m00);  // tâm theo trục Y

            // Tính error so với tâm ảnh
            int centerX = frame.cols / 2;
            int error = cx - centerX;   //error < 0 -> lech sang trai, error > 0 -> lech sang phai

            // Điều khiển động cơ
            int delta = int(kp * error);
            int left  = desiredSpeed - delta;
            int right = desiredSpeed + delta;

            // Send to STM32
            SendMotorSpeed(uart_fd, left, right);

            // Debug
            circle(frame, Point(cx, cy), 5, Scalar(0, 0, 255), -1);
            cout << "Tâm line X: " << cx << ", Y: " << cy << endl;
            line(frame, Point(centerX, 0), Point(centerX, frame.rows), Scalar(0,255,0), 2);
            putText(frame, "Error=" + to_string(error), Point(10,20), FONT_HERSHEY_SIMPLEX, 0.5, Scalar(255,0,0), 1);

            cout << "Error: " << error << " | vL=" << left << " vR=" << right << endl;
        }
        else
        {
            cerr << "Line is not detected!" << endl;
            SendMotorSpeed(uart_fd, 0, 0);
        }

        // 4. Hiển thị kết quả
        imshow("Frame", frame);
        imshow("Binary", binary);

        // 5. Nhấn ESC để thoát
        if (waitKey(1) == 27) break;
    }

    close(uart_fd);
    return 0;
}
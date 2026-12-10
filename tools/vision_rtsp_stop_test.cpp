
#include "stream/rtsp_control_server.h"

#include <arpa/inet.h>
#include <chrono>
#include <iostream>
#include <sys/socket.h>
#include <thread>
#include <unistd.h>

int main()
{
    vision::RtspControlServer server("v=0\r\n");

    // 测试两种情况：
    // 0：没有客户端，RTSP正在等待accept。
    // 1：客户端已经连接，RTSP正在等待recv。
    for (int scenario = 0; scenario < 2; ++scenario)
    {
        server.resetStop();

        bool served_ok = false;

        std::thread server_thread([&]()
        {
            served_ok = server.serveOne(18554);
        });

        std::this_thread::sleep_for(
            std::chrono::milliseconds(350)
        );

        int client_fd = -1;
        bool client_ok = true;

        if (scenario == 1)
        {
            client_fd = ::socket(
                AF_INET,
                SOCK_STREAM | SOCK_CLOEXEC,
                0
            );

            sockaddr_in address{};
            address.sin_family = AF_INET;
            address.sin_port = htons(18554);

            ::inet_pton(
                AF_INET,
                "127.0.0.1",
                &address.sin_addr
            );

            client_ok = client_fd >= 0 &&
                ::connect(
                    client_fd,
                    reinterpret_cast<sockaddr*>(&address),
                    sizeof(address)
                ) == 0;

            std::this_thread::sleep_for(
                std::chrono::milliseconds(200)
            );
        }

        // Simulate the application stopping the vision service.
        server.requestStop();

        // 必须能够等待RTSP线程退出。
        server_thread.join();

        if (client_fd >= 0)
        {
            ::close(client_fd);
        }

        if (!served_ok || !client_ok)
        {
            std::cerr
                << "RTSP STOP FAIL scenario="
                << scenario << '\n';

            return 1;
        }

        std::cout
            << "RTSP STOP PASS scenario="
            << (scenario == 0 ? "idle" : "connected")
            << '\n';
    }

    return 0;
}

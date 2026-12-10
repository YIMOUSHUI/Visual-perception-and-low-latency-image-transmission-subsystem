#include "events/person_presence_processor.h"

#include <iostream>
#include <stdexcept>

#define CHECK(condition)                                                    \
    do                                                                      \
    {                                                                       \
        if (!(condition))                                                   \
        {                                                                   \
            std::cerr << "FAIL line " << __LINE__ << ": " #condition "\n"; \
            return 1;                                                       \
        }                                                                   \
    } while (false)

int main()
{
    using vision::PersonPresenceProcessor;
    using vision::PresenceEventType;

    PersonPresenceProcessor processor({3, 5});

    // 短暂误检不能触发进入。
    CHECK(!processor.onInference(1, 1));
    CHECK(!processor.onInference(2, 0));
    CHECK(!processor.onInference(3, 1));
    CHECK(!processor.onInference(4, 1));
    CHECK(!processor.isPresent());

    // 连续三个成功推理结果检测到人，触发一次事件。
    auto event = processor.onInference(5, 2);
    CHECK(event && event->type == PresenceEventType::PersonAppeared);
    CHECK(event->person_count == 2 && processor.isPresent());
    std::cout << "PASS: three positives -> PersonAppeared\n";

    // 重复推理ID、持续有人，不应重复触发。
    CHECK(!processor.onInference(5, 0));
    CHECK(!processor.onInference(6, 1));
    CHECK(processor.isPresent());
    std::cout << "PASS: duplicate inference ignored\n";

    // 暂时漏检四次不会判定离开。
    for (std::uint64_t id = 7; id <= 10; ++id)
    {
        CHECK(!processor.onInference(id, 0));
    }
    CHECK(processor.isPresent());

    // 再检测到人，应清空连续缺失计数。
    CHECK(!processor.onInference(11, 1));
    for (std::uint64_t id = 12; id <= 15; ++id)
    {
        CHECK(!processor.onInference(id, 0));
    }
    CHECK(processor.isPresent());

    // 连续五次空结果，触发一次清除事件。
    event = processor.onInference(16, 0);
    CHECK(event && event->type == PresenceEventType::PersonCleared);
    CHECK(event->person_count == 0 && !processor.isPresent());
    CHECK(!processor.onInference(17, 0));
    std::cout << "PASS: five negatives -> PersonCleared\n";

    // 人员重新出现可触发第二轮事件。
    CHECK(!processor.onInference(18, 1));
    CHECK(!processor.onInference(19, 1));
    event = processor.onInference(20, 1);
    CHECK(event && event->type == PresenceEventType::PersonAppeared);
    std::cout << "PASS: re-entry event\n";

    // 重新启动模型时必须清空状态和序列号。
    processor.reset();
    CHECK(!processor.isPresent());
    CHECK(!processor.onInference(1, 0));

    bool invalid_rejected = false;
    try
    {
        PersonPresenceProcessor invalid({0, 5});
    }
    catch (const std::invalid_argument&)
    {
        invalid_rejected = true;
    }
    CHECK(invalid_rejected);
    std::cout << "PASS: reset and invalid configuration\n";

    std::cout << "P5.3.1 ALL TESTS PASSED\n";
    return 0;
}

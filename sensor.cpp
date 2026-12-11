#include <iostream>
using namespace std;

int main()
{
    int normal_cnt = 0;
    int warn_cnt = 0;
    int error_cnt = 0;
    int val;

    cout << "请输入一组传感器读数，输入 -1 结束：" << endl;
    while (cin >> val)
    {
        if (val == -1) break; // 输入-1停止

        if (val >= 20 && val <= 80)
        {
            cout << val << " : 正常\n";
            normal_cnt++;
        }
        else if ((val >= 10 && val <= 19) || (val >= 81 && val <= 90))
        {
            cout << val << " : 警告\n";
            warn_cnt++;
        }
        else
        {
            cout << val << " : 异常\n";
            error_cnt++;
        }
    }

    cout << "\n===== 统计结果 =====" << endl;
    cout << "正常：" << normal_cnt << " 次\n";
    cout << "警告：" << warn_cnt << " 次\n";
    cout << "异常：" << error_cnt << " 次\n";

    return 0;
}

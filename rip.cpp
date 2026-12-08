// RIP (Routing Information Protocol) SIMULATION - distance-vector routing
// Build: g++ rip_simulation.cpp -o rip_simulation
//
// 5 routers (R1..R5). Router Rx has its own LAN 192.168.x.0/24.
// Each router starts knowing ONLY its own LAN, then exchanges its routing table
// with its neighbours (update rounds, like RIP's 30-second updates) until nobody
// learns anything new = converged.
//
// RIP rules used here:
//   - metric = hop count, each router adds 1 to what it hears
//   - metric 16 = unreachable (so the longest usable path is 15 hops)
//   - split horizon with poison reverse: a route is advertised back to the
//     neighbour it was learned from with metric 16 (prevents 2-router loops)
//   - news from the current next hop is always believed (even if worse);
//     news from any other neighbour is accepted only if it is better
// (RIP timers - 30s update, 180s invalid, hold-down - are not simulated.)

#include <iostream>
#include <iomanip>
#include <string>
#include <cstdlib>
using namespace std;

const int N = 5;          // routers R1..R5 (stored as 0..4)
const int INF = 16;       // RIP infinity = unreachable

bool linkUp[N][N];        // physical links
int metric[N][N];         // metric[r][d]  : hops from router r to the LAN of router d
int nextHop[N][N];        // nextHop[r][d] : neighbour used to reach d (-1 = none)

string rname(int r) { return "R" + to_string(r + 1); }
string lan(int d)   { return "192.168." + to_string(d + 1) + ".0/24"; }

// Read a whole number from lo to hi, ask again until it is valid
int readInt(const string& prompt, int lo, int hi)
{
    while (true)
    {
        cout << prompt;
        string s;
        if (!getline(cin, s))
            exit(0);

        char* end;
        long v = strtol(s.c_str(), &end, 10);

        if (s.empty() || *end != '\0' || v < lo || v > hi)
        {
            cout << "Please enter a number from " << lo << " to " << hi << ".\n";
            continue;
        }
        return (int)v;
    }
}

void setLink(int a, int b, bool up)
{
    linkUp[a][b] = linkUp[b][a] = up;
}

// Default topology:  R1-R2, R2-R3, R3-R4, R4-R5, R5-R1, R2-R5
void setupTopology()
{
    for (int i = 0; i < N; i++)
        for (int j = 0; j < N; j++)
            linkUp[i][j] = false;

    setLink(0, 1, true);
    setLink(1, 2, true);
    setLink(2, 3, true);
    setLink(3, 4, true);
    setLink(4, 0, true);
    setLink(1, 4, true);
}

// Every router knows only its own LAN (metric 0)
void resetTables()
{
    for (int r = 0; r < N; r++)
        for (int d = 0; d < N; d++)
        {
            metric[r][d] = (r == d) ? 0 : INF;
            nextHop[r][d] = -1;
        }
}

// One round: every router sends its table to every neighbour at the same time.
// Returns how many routes changed.
int oneRound()
{
    int sm[N][N], sn[N][N];            // tables as they were at the start of the round
    for (int r = 0; r < N; r++)
        for (int d = 0; d < N; d++)
        {
            sm[r][d] = metric[r][d];
            sn[r][d] = nextHop[r][d];
        }

    int changes = 0;

    for (int r = 0; r < N; r++)                 // receiver
        for (int n = 0; n < N; n++)             // sender (neighbour)
        {
            if (!linkUp[r][n])
                continue;

            for (int d = 0; d < N; d++)
            {
                if (d == r)
                    continue;                   // my own LAN is always metric 0

                int heard = sm[n][d];
                if (sn[n][d] == r)
                    heard = INF;                // poison reverse

                int nw = heard + 1;
                if (nw > INF)
                    nw = INF;

                bool take = false;

                if (nextHop[r][d] == n)
                    take = (metric[r][d] != nw);            // news from current next hop
                else if (nw < metric[r][d])
                    take = true;                            // better route

                if (take)
                {
                    metric[r][d] = nw;
                    nextHop[r][d] = n;
                    changes++;

                    cout << "   " << rname(r) << " <- " << rname(n) << " : "
                         << lan(d) << " is ";
                    if (nw >= INF)
                        cout << "unreachable\n";
                    else
                        cout << nw << " hop(s) via " << rname(n) << "\n";
                }
            }
        }

    return changes;
}

// Keep exchanging updates until a whole round changes nothing
void converge()
{
    for (int round = 1; round <= 60; round++)
    {
        cout << "Update round " << round << ":\n";
        int changes = oneRound();

        if (changes == 0)
        {
            cout << "   (no changes)\nConverged after " << round - 1
                 << " round(s) with changes.\n";
            return;
        }
    }
    cout << "Did not converge in 60 rounds!\n";
}

void printTable(int r)
{
    cout << "\nRouting table of " << rname(r) << "\n";
    cout << left << setw(18) << "Network" << setw(12) << "Next hop"
         << setw(10) << "Metric" << "Type\n";

    for (int d = 0; d < N; d++)
    {
        cout << left << setw(18) << lan(d);

        if (d == r)
            cout << setw(12) << "-" << setw(10) << 0 << "C (connected)\n";
        else if (metric[r][d] >= INF)
            cout << setw(12) << "-" << setw(10) << INF << "unreachable\n";
        else
            cout << setw(12) << rname(nextHop[r][d]) << setw(10) << metric[r][d]
                 << "R (RIP)\n";
    }
}

void showTables()
{
    int r = readInt("Router number (1-5, 0 = all): ", 0, N);

    if (r == 0)
        for (int i = 0; i < N; i++)
            printTable(i);
    else
        printTable(r - 1);
}

void showTopology()
{
    cout << "\nLinks (every link counts as 1 hop):\n";
    int count = 0;
    for (int i = 0; i < N; i++)
        for (int j = i + 1; j < N; j++)
            if (linkUp[i][j])
            {
                cout << "  " << rname(i) << " -- " << rname(j) << "\n";
                count++;
            }
    if (count == 0)
        cout << "  (no links)\n";

    cout << "LANs: ";
    for (int i = 0; i < N; i++)
        cout << rname(i) << "=" << lan(i) << (i < N - 1 ? "  " : "\n");
}

void tracePath()
{
    int s = readInt("From router (1-5): ", 1, N) - 1;
    int d = readInt("To router's LAN (1-5): ", 1, N) - 1;

    cout << "Path: " << rname(s);

    int cur = s, hops = 0;

    while (cur != d)
    {
        if (metric[cur][d] >= INF || nextHop[cur][d] < 0)
        {
            cout << " -> UNREACHABLE (no route at " << rname(cur) << ")\n";
            return;
        }

        cur = nextHop[cur][d];
        cout << " -> " << rname(cur);

        if (++hops > N)
        {
            cout << "\nRouting loop detected!\n";
            return;
        }
    }

    cout << "\nHops: " << hops << "\n";
}

// A link goes down: both ends immediately mark routes that used it as unreachable
void failLink()
{
    int a = readInt("Link between router (1-5): ", 1, N) - 1;
    int b = readInt("and router (1-5): ", 1, N) - 1;

    if (a == b || !linkUp[a][b])
    {
        cout << "There is no such link.\n";
        return;
    }

    setLink(a, b, false);
    cout << "Link " << rname(a) << "--" << rname(b) << " is DOWN.\n";

    for (int d = 0; d < N; d++)
    {
        if (nextHop[a][d] == b)
        {
            metric[a][d] = INF;
            nextHop[a][d] = -1;
        }
        if (nextHop[b][d] == a)
        {
            metric[b][d] = INF;
            nextHop[b][d] = -1;
        }
    }

    converge();
}

void restoreLink()
{
    int a = readInt("Link between router (1-5): ", 1, N) - 1;
    int b = readInt("and router (1-5): ", 1, N) - 1;

    if (a == b)
    {
        cout << "A router cannot link to itself.\n";
        return;
    }
    if (linkUp[a][b])
    {
        cout << "That link is already up.\n";
        return;
    }

    setLink(a, b, true);
    cout << "Link " << rname(a) << "--" << rname(b) << " is UP.\n";

    converge();
}

int main()
{
    setupTopology();
    resetTables();

    while (true)
    {
        cout << "\n===== RIP SIMULATION =====\n"
             << "1. Show topology\n"
             << "2. Run RIP from scratch (exchange updates until converged)\n"
             << "3. Show routing table(s)\n"
             << "4. Trace path between two routers\n"
             << "5. Fail a link (and re-converge)\n"
             << "6. Restore a link (and re-converge)\n"
             << "7. Exit\n";

        int choice = readInt("Choice: ", 1, 7);

        if (choice == 1)
            showTopology();
        else if (choice == 2)
        {
            resetTables();
            converge();
        }
        else if (choice == 3)
            showTables();
        else if (choice == 4)
            tracePath();
        else if (choice == 5)
            failLink();
        else if (choice == 6)
            restoreLink();
        else
            break;
    }

    return 0;
}

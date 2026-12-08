// OSPFv2 SINGLE-AREA SIMULATION - link-state routing
// Build: g++ ospf_simulation.cpp -o ospf_simulation
//
// 5 routers (R1..R5) in ONE area (Area 0). Router Rx has its own LAN
// 192.168.x.0/24. All links are point-to-point (so no DR/BDR election).
//
// What OSPF does, and what this program does for each step:
//   1. Hello       : neighbours discover each other and form adjacencies
//   2. LSA flooding: every router describes its links in an LSA (with a sequence
//                    number) and floods it; a router accepts an LSA only if it is
//                    NEWER than its copy. Result: every router has the same
//                    link-state database (LSDB).
//   3. SPF         : every router runs Dijkstra on its own LSDB and builds its
//                    routing table. Cost, not hop count, decides the best path.
// When a link changes, the two routers re-originate their LSAs with a higher
// sequence number, flood them, and everyone runs SPF again.
// (Hello/dead timers, LSA ageing and equal-cost multipath are not simulated.)

#include <iostream>
#include <iomanip>
#include <string>
#include <cstdlib>
using namespace std;

const int N = 5;                 // routers R1..R5 (stored as 0..4)
const int INF = 1000000;
const int LAN_COST = 1;          // cost of each router's LAN interface

int cost[N][N];                  // link cost, 0 = no link

struct LSA
{
    int seq;                     // 0 = this router has no copy
    int link[N];                 // advertised cost to each neighbour (0 = none)
};

LSA lsdb[N][N];                  // lsdb[r][o] = router r's copy of the LSA made by router o
int mySeq[N];                    // sequence number of each router's own LSA

int nextHop[N][N];               // routing table: nextHop[r][d]  (-1 = none)
int routeCost[N][N];             // routing table: total cost r -> LAN of d
bool ospfRunning = false;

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

void setCost(int a, int b, int c)
{
    cost[a][b] = cost[b][a] = c;
}

// Default topology: R4-R5 and R1-R5 let you compare OSPF with RIP
void setupTopology()
{
    for (int i = 0; i < N; i++)
        for (int j = 0; j < N; j++)
            cost[i][j] = 0;

    setCost(0, 1, 10);       // R1-R2
    setCost(1, 2, 10);       // R2-R3
    setCost(2, 3, 20);       // R3-R4
    setCost(3, 4, 10);       // R4-R5
    setCost(4, 0, 100);      // R5-R1  (direct but expensive)
    setCost(1, 4, 15);       // R2-R5
}

// Router o creates a NEW version of its own LSA from its current links
void originate(int o)
{
    mySeq[o]++;
    lsdb[o][o].seq = mySeq[o];
    for (int j = 0; j < N; j++)
        lsdb[o][o].link[j] = cost[o][j];
}

// Flooding: routers pass LSAs to neighbours; an LSA is accepted only if newer
void flood()
{
    int round = 0;

    while (true)
    {
        LSA snap[N][N];                  // what everybody holds at the start of the round
        for (int r = 0; r < N; r++)
            for (int o = 0; o < N; o++)
                snap[r][o] = lsdb[r][o];

        int accepted = 0;

        for (int r = 0; r < N; r++)
            for (int n = 0; n < N; n++)
            {
                if (cost[r][n] == 0)
                    continue;            // not neighbours

                for (int o = 0; o < N; o++)
                    if (snap[r][o].seq > lsdb[n][o].seq)
                    {
                        lsdb[n][o] = snap[r][o];
                        accepted++;
                    }
            }

        if (accepted == 0)
            break;

        round++;
        cout << "  Flooding round " << round << ": " << accepted
             << " LSA(s) accepted (older/duplicate LSAs are discarded)\n";
    }
}

// Is there a usable link u->v in router r's database? Both ends must list each other.
bool edge(int r, int u, int v, int& c)
{
    if (lsdb[r][u].seq == 0 || lsdb[r][v].seq == 0)
        return false;
    if (lsdb[r][u].link[v] == 0 || lsdb[r][v].link[u] == 0)
        return false;                    // two-way check

    c = lsdb[r][u].link[v];
    return true;
}

// SPF: Dijkstra from router src, using ONLY src's own database
void spf(int src)
{
    int dist[N], first[N];
    bool done[N];

    for (int i = 0; i < N; i++)
    {
        dist[i] = INF;
        first[i] = -1;
        done[i] = false;
    }
    dist[src] = 0;

    for (int k = 0; k < N; k++)
    {
        int u = -1;
        for (int i = 0; i < N; i++)
            if (!done[i] && dist[i] < INF && (u == -1 || dist[i] < dist[u]))
                u = i;

        if (u == -1)
            break;

        done[u] = true;

        for (int v = 0; v < N; v++)
        {
            int c;
            if (!done[v] && edge(src, u, v, c) && dist[u] + c < dist[v])
            {
                dist[v] = dist[u] + c;
                first[v] = (u == src) ? v : first[u];     // first router on the path
            }
        }
    }

    for (int d = 0; d < N; d++)
    {
        if (dist[d] < INF)
        {
            routeCost[src][d] = dist[d] + LAN_COST;
            nextHop[src][d] = first[d];
        }
        else
        {
            routeCost[src][d] = INF;
            nextHop[src][d] = -1;
        }
    }
}

void runSpfAll()
{
    for (int r = 0; r < N; r++)
        spf(r);
}

// Do all routers hold identical databases?
bool synchronised()
{
    for (int r = 1; r < N; r++)
        for (int o = 0; o < N; o++)
            if (lsdb[r][o].seq != lsdb[0][o].seq)
                return false;
    return true;
}

void runOspf()
{
    // forget everything
    for (int r = 0; r < N; r++)
    {
        mySeq[r] = 0;
        for (int o = 0; o < N; o++)
        {
            lsdb[r][o].seq = 0;
            for (int j = 0; j < N; j++)
                lsdb[r][o].link[j] = 0;
        }
    }

    cout << "\nStep 1 - Hello packets (neighbour discovery):\n";
    int links = 0;
    for (int i = 0; i < N; i++)
        for (int j = i + 1; j < N; j++)
            if (cost[i][j] > 0)
            {
                cout << "  " << rname(i) << " <-> " << rname(j)
                     << " : Hello exchanged, adjacency FULL, cost " << cost[i][j] << "\n";
                links++;
            }
    if (links == 0)
        cout << "  (no links, nothing to do)\n";

    cout << "\nStep 2 - Each router creates its LSA (seq 1) and floods it:\n";
    for (int r = 0; r < N; r++)
        originate(r);
    flood();
    cout << "  LSDB identical on all routers: " << (synchronised() ? "Yes" : "No") << "\n";

    cout << "\nStep 3 - Each router runs SPF (Dijkstra) on its database.\n";
    runSpfAll();

    ospfRunning = true;
    cout << "OSPF converged. Use option 3 to see the routing tables.\n";
}

void showTopology()
{
    cout << "\nLinks (OSPF cost):\n";
    int count = 0;
    for (int i = 0; i < N; i++)
        for (int j = i + 1; j < N; j++)
            if (cost[i][j] > 0)
            {
                cout << "  " << rname(i) << " -- " << rname(j) << "   cost " << cost[i][j] << "\n";
                count++;
            }
    if (count == 0)
        cout << "  (no links)\n";

    cout << "LANs: ";
    for (int i = 0; i < N; i++)
        cout << rname(i) << "=" << lan(i) << (i < N - 1 ? "  " : "\n");
}

void printTable(int r)
{
    cout << "\nRouting table of " << rname(r) << "\n";
    cout << left << setw(18) << "Network" << setw(12) << "Next hop"
         << setw(10) << "Cost" << "Type\n";

    for (int d = 0; d < N; d++)
    {
        cout << left << setw(18) << lan(d);

        if (d == r)
            cout << setw(12) << "-" << setw(10) << LAN_COST << "C (connected)\n";
        else if (routeCost[r][d] >= INF)
            cout << setw(12) << "-" << setw(10) << "-" << "unreachable\n";
        else
            cout << setw(12) << rname(nextHop[r][d]) << setw(10) << routeCost[r][d]
                 << "O (OSPF)\n";
    }
}

bool needRunning()
{
    if (!ospfRunning)
        cout << "Run OSPF first (option 2).\n";
    return ospfRunning;
}

void showTables()
{
    if (!needRunning())
        return;

    int r = readInt("Router number (1-5, 0 = all): ", 0, N);

    if (r == 0)
        for (int i = 0; i < N; i++)
            printTable(i);
    else
        printTable(r - 1);
}

void showLsdb()
{
    if (!needRunning())
        return;

    int r = readInt("Show link-state database of router (1-5): ", 1, N) - 1;

    cout << "\nLSDB of " << rname(r) << " (Area 0)\n";
    for (int o = 0; o < N; o++)
    {
        if (lsdb[r][o].seq == 0)
        {
            cout << "  LSA from " << rname(o) << " : (not received)\n";
            continue;
        }

        cout << "  LSA from " << rname(o) << "  seq " << lsdb[r][o].seq << " : ";
        for (int j = 0; j < N; j++)
            if (lsdb[r][o].link[j] > 0)
                cout << rname(j) << " cost " << lsdb[r][o].link[j] << ", ";
        cout << "LAN " << lan(o) << " cost " << LAN_COST << "\n";
    }
}

// Change a link cost; cost 0 = link down; a cost on a missing link = new link
void changeLink()
{
    if (!needRunning())
        return;

    int a = readInt("Link between router (1-5): ", 1, N) - 1;
    int b = readInt("and router (1-5): ", 1, N) - 1;

    if (a == b)
    {
        cout << "A router cannot link to itself.\n";
        return;
    }

    int c = readInt("New cost (1-65535, 0 = link down): ", 0, 65535);

    if (c == 0 && cost[a][b] == 0)
    {
        cout << "That link does not exist.\n";
        return;
    }

    setCost(a, b, c);

    if (c == 0)
        cout << "\nLink " << rname(a) << "--" << rname(b) << " is DOWN.\n";
    else
        cout << "\nLink " << rname(a) << "--" << rname(b) << " now has cost " << c << ".\n";

    cout << rname(a) << " and " << rname(b) << " originate new LSAs (higher seq) and flood:\n";
    originate(a);
    originate(b);
    flood();

    cout << "  LSDB identical on all routers: " << (synchronised() ? "Yes" : "No (network is split)") << "\n";
    runSpfAll();
    cout << "All routers re-ran SPF.\n";
}

void tracePath()
{
    if (!needRunning())
        return;

    int s = readInt("From router (1-5): ", 1, N) - 1;
    int d = readInt("To router's LAN (1-5): ", 1, N) - 1;

    cout << "Path: " << rname(s);

    int cur = s, hops = 0;

    while (cur != d)
    {
        if (routeCost[cur][d] >= INF || nextHop[cur][d] < 0)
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

    cout << "\nTotal cost: " << routeCost[s][d] << "\n";
}

int main()
{
    setupTopology();

    while (true)
    {
        cout << "\n===== OSPFv2 SINGLE-AREA SIMULATION =====\n"
             << "1. Show topology\n"
             << "2. Run OSPF (Hello, LSA flooding, SPF)\n"
             << "3. Show routing table(s)\n"
             << "4. Show link-state database (LSDB)\n"
             << "5. Change link cost / fail link / add link\n"
             << "6. Trace path between two routers\n"
             << "7. Exit\n";

        int choice = readInt("Choice: ", 1, 7);

        if (choice == 1)
            showTopology();
        else if (choice == 2)
            runOspf();
        else if (choice == 3)
            showTables();
        else if (choice == 4)
            showLsdb();
        else if (choice == 5)
            changeLink();
        else if (choice == 6)
            tracePath();
        else
            break;
    }

    return 0;
}

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <stdint.h>

#define N 16
#define INF 65535u   // uint16_t max value for flood fill
#define CAP (N * N)

#define START_X 1
#define START_Y 1

int dx[4] = {0, 1, 0, -1};
int dy[4] = {-1, 0, 1, 0};
const char *dirName = "NESW";

int real_maze[N][N] = {
    {1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1},
    {1,2,0,0,0,0,0,0,0,1,1,1,1,1,1,1},
    {1,0,1,1,1,1,1,1,0,0,0,0,0,0,0,1},
    {1,0,0,0,0,0,0,1,0,1,1,1,1,1,0,1},
    {1,0,1,0,1,1,1,1,0,0,0,0,0,1,0,1},
    {1,0,1,0,0,0,1,1,1,1,1,1,0,1,0,1},
    {1,0,0,0,1,0,1,0,0,0,0,0,0,1,0,1},
    {1,0,1,0,0,3,1,0,1,1,1,1,1,1,0,1},
    {1,0,1,0,1,0,1,0,1,0,0,0,0,0,0,1},
    {1,0,1,0,1,0,1,0,1,0,1,1,1,1,1,1},
    {1,0,1,0,1,0,1,0,1,0,0,0,0,0,0,1},
    {1,0,1,0,1,0,1,1,1,1,1,1,1,1,0,1},
    {1,0,1,0,0,0,0,0,0,0,0,0,0,1,0,1},
    {1,1,1,1,1,1,1,1,1,1,1,0,0,1,0,1},
    {1,0,0,0,0,0,0,0,0,0,0,0,0,1,0,1},
    {1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1}
};

int known_maze[N][N];

uint16_t flood[N][N];
uint16_t visit_count[N][N];

int16_t rx, ry;     // robot x, y
int8_t heading;     // 0,1,2,3  as north, east south west

int16_t prev_rx = -1, prev_ry = -1;

static inline int turn_penalty_func(int cur_heading, int d) {
    if (d == cur_heading) return 0;
    if ((d + 2) % 4 == cur_heading) return 2;
    return 1;
}


typedef struct {
    int16_t x, y;
} Point;

typedef struct {
    Point data[CAP];
    int head;   
    int tail;   
    int count;  
} QueueCB;

static inline void qcb_init(QueueCB *q) {
    q->head = q->tail = q->count = 0;
}

static inline int qcb_is_empty(const QueueCB *q) { return q->count == 0; }
static inline int qcb_is_full(const QueueCB *q) { return q->count == CAP; }

static inline int qcb_push(QueueCB *q, int16_t x, int16_t y) {
    if (qcb_is_full(q)) return 0;
    q->data[q->tail].x = x;
    q->data[q->tail].y = y;
    q->tail = (q->tail + 1) % CAP;
    q->count++;
    return 1;
}

static inline Point qcb_pop(QueueCB *q) {
    Point p = { -1, -1 };
    if (qcb_is_empty(q)) return p;
    p = q->data[q->head];
    q->head = (q->head + 1) % CAP;
    q->count--;
    return p;
}

void sense_walls_and_update_known() {
    if(real_maze[ry][rx] == 2) known_maze[ry][rx] = 2;
    else if(real_maze[ry][rx] == 3) known_maze[ry][rx] = 3;
    else known_maze[ry][rx] = 0;

    int rel[3] = { heading, (heading+3)%4, (heading+1)%4 };
    for(int i=0;i<3;i++){
        int d = rel[i];
        int nx = rx + dx[d];
        int ny = ry + dy[d];

        if(nx < 0 || nx >= N || ny < 0 || ny >= N) continue;
        if(real_maze[ny][nx] == 1) known_maze[ny][nx] = 1;
        else if(real_maze[ny][nx] == 3) known_maze[ny][nx] = 3;
        else if(real_maze[ny][nx] == 2) known_maze[ny][nx] = 2;
        else known_maze[ny][nx] = 0;
    }
}

// exploration flood fill seeded at FRONTIERS (known-open cells adjacent to unknown)
void flood_fill_update_explore() {
    QueueCB q;
    qcb_init(&q);

    // initialize flood to INF
    for(int y=0;y<N;y++) for(int x=0;x<N;x++) flood[y][x] = INF;

    // identify frontiers: known-open cells (0/2/3) adjacent to unknown (-1)
    int frontier_count = 0;
    for(int y=0;y<N;y++){
        for(int x=0;x<N;x++){
            int cell = known_maze[y][x];
            if(cell == 0 || cell == 2 || cell == 3){ // discovered open/start/goal
                int adjUnknown = 0;
                for(int d=0; d<4; d++){
                    int nx = x + dx[d], ny = y + dy[d];
                    if(nx < 0 || nx >= N || ny < 0 || ny >= N) continue;
                    if(known_maze[ny][nx] == -1) { adjUnknown = 1; break; }
                }
                if(adjUnknown){
                    flood[y][x] = 0;
                    qcb_push(&q, x, y); 
                    frontier_count++;
                }
            }
        }
    }

    // fallback seed if no frontiers
    if(frontier_count == 0){
        int c0 = N/2 - 1, c1 = N/2;
        for(int yy=c0; yy<=c1; yy++){
            for(int xx=c0; xx<=c1; xx++){
                flood[yy][xx] = 0;
                qcb_push(&q, xx, yy);
            }
        }
    }

    // BFS expand
    while(!qcb_is_empty(&q)){
        Point p = qcb_pop(&q);
        int cx = p.x, cy = p.y;
        uint16_t cost = flood[cy][cx];
        for(int d=0; d<4; d++){
            int nx = cx + dx[d], ny = cy + dy[d];
            if(nx < 0 || nx >= N || ny < 0 || ny >= N) continue;
            if(known_maze[ny][nx] == 1) continue; // walls
            if(flood[ny][nx] > cost + 1){
                flood[ny][nx] = cost + 1;
                qcb_push(&q, nx, ny);
            }
        }
    }
}

void flood_fill_update_from_goal(int goalx, int goaly) {
    QueueCB q;
    qcb_init(&q);

    for(int y=0;y<N;y++) for(int x=0;x<N;x++) flood[y][x] = INF;

    flood[goaly][goalx] = 0;
    qcb_push(&q, goalx, goaly);

    while(!qcb_is_empty(&q)){
        Point p = qcb_pop(&q);
        int cx = p.x, cy = p.y;
        uint16_t cost = flood[cy][cx];
        for(int d=0; d<4; d++){
            int nx = cx + dx[d], ny = cy + dy[d];
            if(nx < 0 || nx >= N || ny < 0 || ny >= N) continue;
            if(known_maze[ny][nx] != 0 && known_maze[ny][nx] != 2 && known_maze[ny][nx] != 3) continue;
            if(flood[ny][nx] > cost + 1){
                flood[ny][nx] = cost + 1;
                qcb_push(&q, nx, ny);
            }
        }
    }
}

int choose_next_move_and_step() {
    int bestd = -1;
    int bestScore = 100000000;
    int candidate_found = 0;

    // First pass
    for(int d=0; d<4; d++){
        int nx = rx + dx[d], ny = ry + dy[d];
        if(nx < 0 || nx >= N || ny < 0 || ny >= N) continue;
        if(known_maze[ny][nx] == 1) continue; // wall
        if(prev_rx == nx && prev_ry == ny) continue; // skip previous in first pass

        candidate_found = 1;

        int penalty = turn_penalty_func(heading, d);
        
        int isFrontier = 0;
        if(known_maze[ny][nx] == 0 || known_maze[ny][nx] == 2 || known_maze[ny][nx] == 3){
            for(int dd=0; dd<4; dd++){
                int fx = nx + dx[dd], fy = ny + dy[dd];
                if(fx < 0 || fx >= N || fy < 0 || fy >= N) continue;
                if(known_maze[fy][fx] == -1){ isFrontier = 1; break; }
            }
        }
        
        int frontierBoost = isFrontier ? -20000 : 0;
        int visitPenalty = visit_count[ny][nx] * 200;
        int score = (int)flood[ny][nx] * 100 + penalty * 20 + visitPenalty + frontierBoost;

        if(bestd == -1 || score < bestScore){
            bestScore = score;
            bestd = d;
        }
    }

    // Second pass: allow backtracking if needed
    if(!candidate_found){
        for(int d=0; d<4; d++){
            int nx = rx + dx[d], ny = ry + dy[d];
            if(nx < 0 || nx >= N || ny < 0 || ny >= N) continue;
            if(known_maze[ny][nx] == 1) continue;

            int penalty = turn_penalty_func(heading, d);
            int isFrontier = 0;
            if(known_maze[ny][nx] == 0 || known_maze[ny][nx] == 2 || known_maze[ny][nx] == 3){
                for(int dd=0; dd<4; dd++){
                    int fx = nx + dx[dd], fy = ny + dy[dd];
                    if(fx < 0 || fx >= N || fy < 0 || fy >= N) continue;
                    if(known_maze[fy][fx] == -1){ isFrontier = 1; break; }
                }
            }
            int frontierBoost = isFrontier ? -20000 : 0;
            int visitPenalty = visit_count[ny][nx] * 200;
            int score = (int)flood[ny][nx] * 100 + penalty * 20 + visitPenalty + frontierBoost;
            if(bestd == -1 || score < bestScore){
                bestScore = score;
                bestd = d;
            }
        }
    }

    if(bestd == -1) return -1; 
    
    prev_rx = rx; prev_ry = ry;
    heading = bestd;
    rx += dx[heading];
    ry += dy[heading];
    if(rx >=0 && rx < N && ry >=0 && ry < N) visit_count[ry][rx]++;

    return heading;
}

// Reconstruct shortest path using flood map
int reconstruct_path_from_to(int sx, int sy, int gx, int gy, int *pathx, int *pathy, int maxlen) {
    int len = 0;
    int cx = sx, cy = sy;
    if(flood[cy][cx] >= INF) return -1; // no path
    pathx[len] = cx; pathy[len] = cy; len++;
    while(!(cx==gx && cy==gy) && len < maxlen){
        int bestd=-1;
        uint16_t bestv = flood[cy][cx];
        for(int d=0; d<4; d++){
            int nx = cx + dx[d], ny = cy + dy[d];
            if(nx < 0 || nx >= N || ny < 0 || ny >= N) continue;
            if(known_maze[ny][nx] != 0 && known_maze[ny][nx] != 2 && known_maze[ny][nx] != 3) continue;
            if(flood[ny][nx] < bestv){
                bestv = flood[ny][nx];
                bestd = d;
            }
        }
        if(bestd == -1) return -1; // stuck, no path
        cx += dx[bestd]; cy += dy[bestd];
        pathx[len] = cx; pathy[len] = cy; len++;
    }
    return len;
}

void print_known_map() {
    printf("Known map (row y, col x). R = robot\n");
    for(int y=0;y<N;y++){
        for(int x=0;x<N;x++){
            if(x==rx && y==ry) { printf("R "); continue; }
            if(known_maze[y][x] == -1) printf("? ");
            else if(known_maze[y][x] == 1) printf("# ");
            else if(known_maze[y][x] == 3) printf("G ");
            else if(known_maze[y][x] == 2) printf("S ");
            else printf(". ");
        }
        printf("\n");
    }
    printf("\n");
}

int main(void) {
    // initialise known_maze and visit_count
    for(int y=0;y<N;y++) for(int x=0;x<N;x++){ known_maze[y][x] = -1; visit_count[y][x] = 0; }

    int sx = START_X;
    int sy = START_Y;

    rx = START_X;
    ry = START_Y;
    heading = 2; // south

    known_maze[ry][rx] = 2;
    visit_count[ry][rx] = 1;

    printf("Start at (%d,%d). Begin exploration... \n", (int)rx, (int)ry);

    int step = 0;
    int goal_found = 0;
    int goalx=-1, goaly=-1;

    while(!goal_found && step < 20000) {
        sense_walls_and_update_known();
        flood_fill_update_explore();
        int movedir = choose_next_move_and_step();
        if(movedir == -1) {
            printf("No move possible, exploration stuck.\n");
            break;
        }
        step++;
        printf("Exploration step %4d: moved %c to (%d,%d)\n", step, dirName[movedir], (int)rx, (int)ry);

        if(real_maze[ry][rx] == 3) {
            goal_found = 1;
            goalx = rx; goaly = ry;
            printf("Goal discovered at (%d,%d) after %d steps of exploration.\n", (int)goalx, (int)goaly, step);
            known_maze[goaly][goalx] = 3;
            break;
        }

        print_known_map();
    }

    if(!goal_found){
        printf("Exploration ended without finding goal (steps=%d).\n", step);
        return 0;
    }

    // Run 2: compute flood from discovered goal using known_maze only
    flood_fill_update_from_goal(goalx, goaly);

    int pathx[N*N], pathy[N*N];
    int pathlen = reconstruct_path_from_to(sx, sy, goalx, goaly, pathx, pathy, N*N);

    printf("Run 2 path length (start->goal) = %d steps. Path:\n", pathlen-1);
    for(int i=0;i<pathlen;i++){
        printf(" -> (%d,%d)", pathx[i], pathy[i]);
    }
    printf("\n");

    if(pathlen > 0) {
        printf("\n=== FINAL PATH DRAWN IN KNOWN MAZE ===\n");
        char maze_draw[N][N];
        for(int y=0;y<N;y++){
            for(int x=0;x<N;x++){
                if(known_maze[y][x] == -1) maze_draw[y][x] = '?';
                else if(known_maze[y][x] == 1) maze_draw[y][x] = '#';
                else if(known_maze[y][x] == 2) maze_draw[y][x] = 'S';
                else if(known_maze[y][x] == 3) maze_draw[y][x] = 'G';
                else maze_draw[y][x] = '.';
            }
        }
        for(int i=0;i<pathlen;i++){
            int px = pathx[i], py = pathy[i];
            if(px < 0 || px >= N || py < 0 || py >= N) continue;
            if(maze_draw[py][px] == '.' || maze_draw[py][px] == '?') maze_draw[py][px] = '*';
        }
        for(int y=0;y<N;y++){
            for(int x=0;x<N;x++){
                printf("%c ", maze_draw[y][x]);
            }
            printf("\n");
        }
    } else {
        printf("\nNo final path to print (pathlen=%d).\n", pathlen);
    }

    return 0;
}
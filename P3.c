#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include <pthread.h>
#include <semaphore.h>
#include <sys/time.h>

//======= Basic structs provided by the assignment =======

typedef struct { // basic direction structure
    char dir_original; // where the car is coming from
    char dir_target; // where the car is heading to
} directions;

typedef struct { // car data passed into each thread
    int cid; // car ID
    double arrival_time; // time the car arrives at the intersection
    directions dir; // direction pair (from,to)
} car_t;

//======= Timing setup =======

struct timeval start_time; // simulated start time after which all other events happen

// overall program counter --> keeps track and returns the given time computed since start_time 
double now_sec() {
    struct timeval t;
    gettimeofday(&t, NULL);
    return (t.tv_sec - start_time.tv_sec)
         + (t.tv_usec - start_time.tv_usec)/1e6;
}

// a spin loop is used, since thread sleeping through usleep() might introduce errors when many cars (threads) attempt to synchronize
// Spin should provide deterministic behavior for output logs
void Spin(double sec) {
    double s = now_sec();
    while (now_sec() - s < sec) {}
}

//======= Event printer =======
void print_event(const char *msg, car_t *c) {
    printf("Time %.1f: Car %d (%c %c) %s\n",
           now_sec(), // time
           c->cid, // car ID
           c->dir.dir_original, // direction (from)
           c->dir.dir_target, // direction (to)
           msg); // "arriving", "crossing", "exiting"
    fflush(stdout);
}

//======= Quadrant mapping =======

// A=0
// B=1
// C=2
// D=3

// a car's path determines precisely which quadrants must be locked --> avoids collisions

typedef struct {
    int q[3]; 
    int n;
} quadset;

// provides a precise mapping of directions (from, to) and their respective critical zones
void map_quadrants(char o, char t, quadset *qs) {
    qs->n = 0;

    // from south (^)
    if (o=='^') {
        if (t=='^') { qs->q[0]=3; qs->q[1]=1; qs->n=2; } // to north --> straight
        else if (t=='>') { qs->q[0]=3; qs->n=1; } // to east --> right turn
        else if (t=='<') { qs->q[0]=3; qs->q[1]=1; qs->q[2]=0; qs->n=3; } // to west --> left turn
    }

    // from west (>)
    else if (o=='>') {
        if (t=='>') { qs->q[0]=2; qs->q[1]=3; qs->n=2; } // to east --> straight
        else if (t=='v') { qs->q[0]=2; qs->n=1; } // to south --> right turn
        else if (t=='^') { qs->q[0]=2; qs->q[1]=3; qs->q[2]=1; qs->n=3; } // to north --> left turn
    }

    // from north (v)
    else if (o=='v') {
        if (t=='v') { qs->q[0]=0; qs->q[1]=2; qs->n=2; } // to south --> straight
        else if (t=='<') { qs->q[0]=0; qs->n=1; } // to west --> right turn
        else if (t=='>') { qs->q[0]=0; qs->q[1]=2; qs->q[2]=3; qs->n=3; } // to east --> left turn
    }

    // from east (<)
    else if (o=='<') {
        if (t=='<') { qs->q[0]=1; qs->q[1]=0; qs->n=2; } // to west --> straight
        else if (t=='^') { qs->q[0]=1; qs->n=1; } // to north --> right turn
        else if (t=='v') { qs->q[0]=1; qs->q[1]=0; qs->q[2]=2; qs->n=3; } // to south --> left turn
    }

    // sorts quadrants to avoid deadlock --> A, B, C, D --> 0, 1, 2, 3
    for (int i=0;i<qs->n;i++)
        for (int j=i+1;j<qs->n;j++)
            if (qs->q[j] < qs->q[i]) {
                int tmp = qs->q[i];
                qs->q[i] = qs->q[j];
                qs->q[j] = tmp;
            }
}

// one mutex per quadrant (A, B, C, D or 0, 1, 2, 3).
pthread_mutex_t QUAD[4];

//======= Per-direction head-of-line (HOL) semaphores =======
// each direction is assigned a semaphore initialied to 1
// only one car per direction may begin its crossing attempt at a time --> enforces per-direction FIFO
// quadrant locks prevent actual collisions

sem_t HOL[4];

int dir_index(char d) {
    if (d=='^') return 0;
    if (d=='>') return 1;
    if (d=='v') return 2;
    return 3; // '<'
}

//======= Global arrival order control (four-way-stop) =======

// enforces a global First-In-First-Out (FIFO) order, regardless of direction <-> safe
// allows for parallel crossing through disjoint quadrants

pthread_mutex_t order_lock = PTHREAD_MUTEX_INITIALIZER;
pthread_cond_t  order_cv   = PTHREAD_COND_INITIALIZER;

int next_seq = 0; // assigned arrival order after the 2s mandatory stop

// state struct assigned to each car
typedef struct {
    car_t c;
    int seq; // global arrival order
    int arrived; // set to true after mandatory 2s wait at stop sign
    int waiting; // waiting at stop sign --> blocks others
    int crossing; // currently crossing --> does not block
} state_t;

state_t S[8]; // defines 8 cars to be created

//======= Arrival =======

// cars sleep until their designated arrival_time, printing "arriving" afterwards
// fter that, they simulate the mandatory 2-second full stop --> usleep(2000000)
// when finished, they receive a global sequence number --> int seq
// controls fairness across all four directions 

void ArriveIntersection(car_t *c) {

    double w = c->arrival_time - now_sec();
    if (w > 0) usleep((useconds_t)(w*1e6));

    print_event("arriving", c);

    // simulate 2-second stop
    usleep(2000000);

    // assign global arrival order
    pthread_mutex_lock(&order_lock);
    S[c->cid-1].seq = next_seq++;
    S[c->cid-1].arrived = 1; // arrived
    S[c->cid-1].waiting = 1; // now waiting at stop sign
    pthread_cond_broadcast(&order_cv);
    pthread_mutex_unlock(&order_lock);
}

//======= Crossing =======

void CrossIntersection(car_t *c) {
    int id = c->cid - 1;
    state_t *me = &S[id];

    // determines direction and quadrants needed
    int d = dir_index(c->dir.dir_original);
    quadset q;
    map_quadrants(c->dir.dir_original, c->dir.dir_target, &q);

    // must be the first for its direction
    sem_wait(&HOL[d]);

    // ===== stop-sign precedence enforcement =====
    pthread_mutex_lock(&order_lock);

    int can_go;
    do {
        can_go = 1;

        for (int i = 0; i < 8; i++) {
            if (i == id) continue;

            // earlier arrival
            if (S[i].waiting && S[i].seq < me->seq) {
                if (S[i].c.dir.dir_original != c->dir.dir_original) {
                    can_go = 0;
                    break;
                }
            }
        }

        if (!can_go)
            pthread_cond_wait(&order_cv, &order_lock);

    } while (!can_go);

    me->waiting = 0; // not waiting --> no longer blocking others
    me->crossing = 1; // crossing
    pthread_cond_broadcast(&order_cv);

    pthread_mutex_unlock(&order_lock);
    // ===== end stop-sign precedence =====

    // locks each required quadrant to guarantee collision-free execution
    for (int i = 0; i < q.n; i++)
        pthread_mutex_lock(&QUAD[q.q[i]]);

    print_event("crossing", c);

    // release head-of-line so next car in same direction may proceed
    sem_post(&HOL[d]);

    // simulate actual crossing duration
    char o = c->dir.dir_original;
    char t = c->dir.dir_target;
    if (o == t) Spin(4.0); // straight
    else if ((o=='^'&&t=='>') || (o=='>'&&t=='v') ||
             (o=='v'&&t=='<') || (o=='<'&&t=='^'))
        Spin(3.0); // right turn
    else
        Spin(5.0); // left turn

    // releases quadrants
    for (int i = 0; i < q.n; i++)
        pthread_mutex_unlock(&QUAD[q.q[i]]);

    // crossing finished
    pthread_mutex_lock(&order_lock);
    me->crossing = 0;
    pthread_cond_broadcast(&order_cv);
    pthread_mutex_unlock(&order_lock);
}

//======= Exiting =======
void ExitIntersection(car_t *c) {
    print_event("exiting", c);
}

//======= Car thread =======

// each thread simulates one car from arrival --> crossing --> exit
void *CarThread(void *arg) {
    car_t *c = (car_t*)arg;
    ArriveIntersection(c);
    CrossIntersection(c);
    ExitIntersection(c);
    return NULL;
}

//======= Operation entrypoint =======
int main() {

    gettimeofday(&start_time, NULL);

    // initializes quadrant locks
    for (int i=0;i<4;i++)
        pthread_mutex_init(&QUAD[i], NULL);

    // one semaphore per direction --> all set with 1
    for (int i=0;i<4;i++)
        sem_init(&HOL[i], 0, 1);

    // initializes cars provided by the assignment
    car_t cars[8] = {
        {1,1.1,{'^','^'}},
        {2,2.2,{'^','^'}},
        {3,3.3,{'^','<'}},
        {4,4.4,{'v','v'}},
        {5,5.5,{'v','>'}},
        {6,6.6,{'^','^'}},
        {7,7.7,{'>','^'}},
        {8,8.8,{'<','^'}}
    };

    // initializes internal car states
    for (int i=0;i<8;i++) {
        S[i].arrived = 0;
        S[i].waiting = 0;
        S[i].crossing = 0;
        S[i].seq = -1;
        S[i].c = cars[i];
    }

    // creates cars (threads)
    pthread_t th[8];
    for (int i=0;i<8;i++)
        pthread_create(&th[i], NULL, CarThread, &cars[i]);

    // waits for all to finish
    for (int i=0;i<8;i++)
        pthread_join(th[i], NULL);

    return 0;
}

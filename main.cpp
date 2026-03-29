// shadow_runner.cpp
// Compile: g++ -std=c++17 main.cpp -O2 -o game.exe

#define _USE_MATH_DEFINES
#include <bits/stdc++.h>
#include <cmath>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

using namespace std;

struct Vec2 { int x,y; bool operator==(Vec2 const& o) const { return x==o.x && y==o.y; } };
struct Grid {
    int w,h;
    vector<string> tiles;
    Grid(int w_, int h_): w(w_), h(h_), tiles(h_, string(w_, '.')) {}
    char at(int x,int y) const { if(x<0||y<0||x>=w||y>=h) return '#'; return tiles[y][x]; }
    bool walkable(int x,int y) const { return at(x,y) != '#'; }
    void set(int x,int y,char c){ if(x>=0&&y>=0&&x<w&&y<h) tiles[y][x]=c; }
    void draw_with_entities(const vector<string>& overlay) const {
        for(int y=0;y<h;y++){
            for(int x=0;x<w;x++){
                if(!overlay[y].empty() && overlay[y][x] != '\0') cout << overlay[y][x];
                else cout << tiles[y][x];
            }
            cout<<"\n";
        }
    }
};

struct Node { Vec2 p; int g,f; Node(Vec2 p_, int g_, int f_): p(p_), g(g_), f(f_) {} };
struct NodeCmp { bool operator()(Node const& a, Node const& b) const { return a.f > b.f; } };

vector<Vec2> neighbors4(Vec2 p){
    return { {p.x+1,p.y}, {p.x-1,p.y}, {p.x,p.y+1}, {p.x,p.y-1} };
}

int manhattan(Vec2 a, Vec2 b){ return abs(a.x-b.x)+abs(a.y-b.y); }

vector<Vec2> astar(const Grid& g, Vec2 start, Vec2 goal){
    if(!(g.walkable(goal.x,goal.y) && g.walkable(start.x,start.y))) return {};
    int W=g.w, H=g.h;
    vector<int> gscore(W*H, INT_MAX);
    vector<int> fscore(W*H, INT_MAX);
    auto idx=[&](Vec2 p){ return p.y*W + p.x; };
    vector<Vec2> came_from(W*H, {-1,-1});
    priority_queue<Node, vector<Node>, NodeCmp> open;
    gscore[idx(start)] = 0;
    fscore[idx(start)] = manhattan(start,goal);
    open.emplace(start, 0, fscore[idx(start)]);

    while(!open.empty()){
        Node cur = open.top(); open.pop();
        Vec2 p = cur.p;
        if(p == goal){
            vector<Vec2> path;
            Vec2 curp = goal;
            while(!(curp == start)){
                path.push_back(curp);
                curp = came_from[idx(curp)];
            }
            path.push_back(start);
            reverse(path.begin(), path.end());
            return path;
        }
        for(auto n: neighbors4(p)){
            if(n.x<0||n.y<0||n.x>=W||n.y>=H) continue;
            if(!g.walkable(n.x,n.y)) continue;
            int tentative = gscore[idx(p)] + 1;
            if(tentative < gscore[idx(n)]){
                came_from[idx(n)] = p;
                gscore[idx(n)] = tentative;
                fscore[idx(n)] = tentative + manhattan(n,goal);
                open.emplace(n, gscore[idx(n)], fscore[idx(n)]);
            }
        }
    }
    return {};
}

vector<Vec2> bresenhamLine(Vec2 a, Vec2 b){
    vector<Vec2> pts;
    int x0=a.x, y0=a.y, x1=b.x, y1=b.y;
    int dx = abs(x1-x0), sx = x0<x1 ? 1 : -1;
    int dy = -abs(y1-y0), sy = y0<y1 ? 1 : -1;
    int err = dx+dy;
    while(true){
        pts.push_back({x0,y0});
        if(x0==x1 && y0==y1) break;
        int e2 = 2*err;
        if(e2 >= dy){ err += dy; x0 += sx; }
        if(e2 <= dx){ err += dx; y0 += sy; }
    }
    return pts;
}

double deg2rad(double d){ return d * (M_PI/180.0); }

struct Guard {
    Vec2 pos, facing;
    vector<Vec2> patrol;
    int patrol_i = 0;
    vector<Vec2> path;
    int path_step = 0;
    int vision_range = 6;
    double vision_half_angle_deg = 30.0;

    Guard(Vec2 p, Vec2 f): pos(p), facing(f) {}
    void set_patrol(const vector<Vec2>& pts){ patrol = pts; patrol_i = 0; }

    void update_facing_toward(Vec2 target){
        int dx = target.x - pos.x;
        int dy = target.y - pos.y;
        if(abs(dx) > abs(dy)) facing = { (dx>0)?1:-1, 0 };
        else if(dy != 0) facing = {0, (dy>0)?1:-1};
    }

    void step(Grid const& grid){
        if(path.empty() || path_step >= (int)path.size()){
            if(patrol.empty()) return;
            Vec2 target = patrol[patrol_i];
            path = astar(grid, pos, target);
            path_step = 1;
            if(path.empty()){
                patrol_i = (patrol_i+1) % patrol.size();
            }
        }
        if(path_step < (int)path.size()){
            Vec2 next = path[path_step];
            update_facing_toward(next);
            pos = next;
            path_step++;
            if(path_step >= (int)path.size()){
                patrol_i = (patrol_i+1) % max(1,(int)patrol.size());
            }
        }
    }

    bool sees_player(const Grid& grid, Vec2 player){
        int dx = player.x - pos.x;
        int dy = player.y - pos.y;
        double dist = sqrt(dx*dx + dy*dy);
        if(dist > vision_range) return false;

        double fx = facing.x, fy = facing.y;
        if(fx==0 && fy==0) fy = 1;

        double dot = fx*dx + fy*dy;
        double magf = sqrt(fx*fx + fy*fy);
        double magv = sqrt(dx*dx + dy*dy);
        if(magv < 1e-6) return true;

        double cosang = dot / (magf*magv);
        cosang = max(-1.0, min(1.0, cosang));
        double angle_deg = acos(cosang) * (180.0 / M_PI);

        if(angle_deg > vision_half_angle_deg) return false;

        auto line = bresenhamLine(pos, player);
        for(size_t i=1;i<line.size();++i){
            if(!grid.walkable(line[i].x, line[i].y)) return false;
        }
        return true;
    }
};

char read_input_char(){
    string s;
    getline(cin, s);
    if(s.size()==0) return '\n';
    return s[0];
}

int main(){
    ios::sync_with_stdio(false);
    cin.tie(nullptr);

    int W=28, H=15;
    Grid grid(W,H);

    for(int x=0;x<W;x++){ grid.set(x,0,'#'); grid.set(x,H-1,'#'); }
    for(int y=0;y<H;y++){ grid.set(0,y,'#'); grid.set(W-1,y,'#'); }

    for(int x=2;x<10;x++) grid.set(x,3,'#');
    for(int y=4;y<10;y++) grid.set(12,y,'#');
    for(int x=14;x<24;x++) grid.set(x,8,'#');

    grid.set(7,10,'#'); grid.set(8,10,'#'); grid.set(9,10,'#');
    grid.set(20,4,'#'); grid.set(20,5,'#');

    Vec2 player{2,2};

    Guard guard1({10,6}, {1,0});
    guard1.set_patrol({{10,6}, {16,6}, {16,2}, {10,2}});

    Guard guard2({22,11}, {-1,0});
    guard2.vision_range = 7;
    guard2.vision_half_angle_deg = 40;
    guard2.set_patrol({{22,11}, {22,5}, {18,5}, {18,11}});

    vector<Guard> guards = {guard1, guard2};

    bool running = true, caught = false;

    cout << "Shadow Runner (console demo). Controls: w/a/s/d + Enter. q=quit.\n";

    while(running){
        vector<string> overlay(grid.h, string(grid.w, '\0'));

        // guards with vision
        for(auto &g : guards){
            Vec2 gp = g.pos;
            overlay[gp.y][gp.x] = 'G';

            for(int dy=-g.vision_range; dy<=g.vision_range; ++dy){
                for(int dx=-g.vision_range; dx<=g.vision_range; ++dx){
                    Vec2 c{gp.x+dx, gp.y+dy};
                    if(c.x<0||c.y<0||c.x>=W||c.y>=H) continue;

                    double dist = sqrt(dx*dx+dy*dy);
                    if(dist > g.vision_range) continue;

                    double fx=g.facing.x, fy=g.facing.y;
                    double dot=fx*dx+fy*dy;
                    double magf=sqrt(fx*fx+fy*fy);
                    double magv=sqrt(dx*dx+dy*dy);

                    if(magv<1e-6) continue;

                    double cosang = dot/(magf*magv);
                    cosang = max(-1.0, min(1.0, cosang));
                    double angle_deg = acos(cosang)*(180.0/M_PI);
                    if(angle_deg > g.vision_half_angle_deg) continue;

                    auto line = bresenhamLine(gp,c);
                    bool blocked=false;
                    for(size_t k=1;k<line.size();++k){
                        if(!grid.walkable(line[k].x,line[k].y)){ blocked=true; break; }
                    }
                    if(!blocked && overlay[c.y][c.x]=='\0')
                        overlay[c.y][c.x] = '.';
                }
            }
        }

        overlay[player.y][player.x]='P';

        system("cls");
        grid.draw_with_entities(overlay);

        if(caught){
            cout<<"\nYou were seen! Game Over.\n";
            cout<<"Press r to restart, q to quit.\n";
            char c=read_input_char();
            if(c=='r'){
                player={2,2};
                guards[0].pos={10,6};
                guards[1].pos={22,11};
                for(auto &g:guards){g.path.clear();g.path_step=0;}
                caught=false;
                continue;
            } else break;
        }

        cout<<"\nMove (w/a/s/d, q=quit): ";
        char in = read_input_char();
        if(in=='q') break;

        Vec2 newp=player;
        if(in=='w') newp.y--;
        if(in=='s') newp.y++;
        if(in=='a') newp.x--;
        if(in=='d') newp.x++;
        if(grid.walkable(newp.x,newp.y)) player=newp;

        for(auto &g:guards) g.step(grid);

        for(auto &g:guards)
            if(g.sees_player(grid,player)) caught=true;
    }

    cout<<"Bye!\n";
    return 0;
}


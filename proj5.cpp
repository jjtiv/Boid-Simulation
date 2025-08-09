#include <iostream>
#include <fstream>
#include <strstream>
#include <math.h>
#include <cmath>
//#include <C:\Toolbox\Eigen3\Eigen\Dense>
#include <Eigen/Dense>
#define MAX std::numeric_limits<double>::max()

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif


using namespace std;

//structs for storage
struct Bord{
    Eigen::Vector3d pos, velo;
};

struct Frame{
    vector<Bord> bordVec;
};

struct Food{
    Eigen::Vector3d pos;
};

struct Animator{
    double size;
    double neighbor_radius;
    double mass;
    double collision;
    double centering;
    double velocity;
    double hunger;
    double damping;
    double dt;
    int framerate; 
    int length;

    vector<Bord> bordVec;
    vector<Food> foodVec;
    vector<Frame> frames;
};


//Parses the input file
void parseFile(Animator& animator, char* inputFile){
    ifstream file(inputFile);
    //checks if opem
    if(!file.is_open()){
        cout << "Unable to open file." << endl;
        return;
    }

    //dummy variables
    string line;
    string ch;
    //flags to determine what is currently being parsed
    bool inBord = false;
    bool inFood = false;

    //while file still has lines
    while(getline(file,line)){
        //first line of init data
        if(!inBord && !inFood){
            stringstream ss(line);
            ss >> animator.size >> animator.neighbor_radius >> animator.mass >> animator.collision >> animator.centering >> animator.velocity >> animator.hunger >> animator.damping >> animator.dt >> animator.framerate >> animator.length;
            inBord = true;
            //parsing food
        }else if(inBord && !inFood){
            stringstream bordss(line);
            int bordCount = 0;
            bordss >> bordCount;
            for(int i = 0; i < bordCount; i++){
                getline(file, line);
                if(line == "" || line == "\n"){
                    i--;
                    continue;
                }
                //parses the string to make it into usable numbers
                Bord tempBord;
                stringstream perBordss(line);
                string one, two;
                perBordss >> one >> two;
                one = one.substr(1, one.size() - 2);
                two = two.substr(1, two.size() - 2);
                stringstream posVecss(one);
                stringstream veloVecss(two);
                Eigen::Vector3d posVec, veloVec;
                string ptempx, ptempy, ptempz, vtempx, vtempy, vtempz;
                getline(posVecss, ptempx, ',');
                getline(posVecss, ptempy, ',');
                getline(posVecss, ptempz, ',');

                getline(veloVecss, vtempx, ',');
                getline(veloVecss, vtempy, ',');
                getline(veloVecss, vtempz, ',');

                tempBord.pos.x() = stod(ptempx);
                tempBord.pos.y() = stod(ptempy);
                tempBord.pos.z() = stod(ptempz);

                tempBord.velo.x() = stod(vtempx);
                tempBord.velo.y() = stod(vtempy);
                tempBord.velo.z() = stod(vtempz);
                
                animator.bordVec.push_back(tempBord);
            }
            inBord = false;
            inFood = true;
        }else if(!inBord && inFood){
            //parsing food
            //Extra Credit
            stringstream bordss(line);
            int foodCount = 0;
            bordss >> foodCount;
            for(int i = 0; i < foodCount; i++){
                getline(file, line);
                if(line == "" || line == "\n"){
                    i--;
                    continue;
                }
                //parses the string to make it into usable numbers
                Food tempBord;
                stringstream perBordss(line);
                string one;
                perBordss >> one;
                one = one.substr(1, one.size() - 2);
                stringstream posVecss(one);
                Eigen::Vector3d posVec;
                string ptempx, ptempy, ptempz;
                getline(posVecss, ptempx, ',');
                getline(posVecss, ptempy, ',');
                getline(posVecss, ptempz, ',');

                tempBord.pos.x() = stod(ptempx);
                tempBord.pos.y() = stod(ptempy);
                tempBord.pos.z() = stod(ptempz);
                
                animator.foodVec.push_back(tempBord);
            }

            inFood = false;
        }
    }
    file.close();

}


// writes the frame data to a output. This is what you view
void writeFile(Animator& animator, char* outputFile){
    ofstream out(outputFile);
    //checks if file is open
    if (!out) {
        cout << "Failed to open." << endl;
        return;
    }

    //simply pastes the data of all frames and ever boid in frame
    out << animator.length << " " << animator.framerate << "\n";
    for(int i = 0; i < animator.length; i++){
        out << animator.bordVec.size() << "\n";
        for(long long unsigned int j = 0; j < animator.bordVec.size(); j++){
            // out << "[" << animator.bordVec.at(j).pos.x() << "," << animator.bordVec.at(j).pos.y() << "," << animator.bordVec.at(j).pos.z() << "] [";
            // out << animator.bordVec.at(j).velo.x() << "," << animator.bordVec.at(j).velo.y() << "," << animator.bordVec.at(j).velo.z() << "]\n";
            out << "[" << animator.frames.at(i).bordVec.at(j).pos.x() << "," <<animator.frames.at(i).bordVec.at(j).pos.y() << "," << animator.frames.at(i).bordVec.at(j).pos.z() << "] ";
            out << "[" << animator.frames.at(i).bordVec.at(j).velo.x() << "," << animator.frames.at(i).bordVec.at(j).velo.y() << "," << animator.frames.at(i).bordVec.at(j).velo.z() << "]\n";
        }
        out << "0\n";
    }
}

//finds the neighbords of boids using the radius read in. Used in calculations
vector<Bord> findNeighbors(Animator& animator, Bord target){
    vector<Bord> neighbors;
    for(Bord& other: animator.bordVec){
        if(&other == &target){
            continue;
        }

        if((target.pos - other.pos).norm() <= animator.neighbor_radius){
            neighbors.push_back(other);
        }
    }

    return neighbors;
}


//makes sure boids stay inside their designated box
void enforceBounds(Bord& b) {
    double bb = 0.001; //bb is box bias
    //bias might not be needed, but helped with some issues.

    if (b.pos.x() < -0.5) {
        b.velo.x() *= -1;
        b.pos.x() = -0.5 + bb;
    } else if (b.pos.x() > 0.5) {
        b.velo.x() *= -1;
        b.pos.x() = 0.5 - bb;
    }

    if (b.pos.y() < -0.25) {
        b.velo.y() *= -1;
        b.pos.y() = -0.25 + bb;
    } else if (b.pos.y() > 0.25) {
        b.velo.y() *= -1;
        b.pos.y() = 0.25 - bb;
    }

    if (b.pos.z() < -0.125) {
        b.velo.z() *= -1;
        b.pos.z() = -0.125 + bb;
    } else if (b.pos.z() > 0.125) {
        b.velo.z() *= -1;
        b.pos.z() = 0.125 - bb;
    }
}

//prevents boids from coliding with their neighbors
Eigen::Vector3d collisionAvoid(Animator& animator, Bord& target, vector<Bord> neighbors){
    Eigen::Vector3d avoidVec(0.0, 0.0, 0.0);
    if(neighbors.empty()){
        return avoidVec;
    }

    for(Bord& other: neighbors){
        if(&other == &target){
            continue;
        }

        if((target.pos - other.pos).norm() > 0){
            avoidVec += (target.pos - other.pos).normalized() / ((target.pos - other.pos).norm() * (target.pos - other.pos).norm());
        }
    }
    return avoidVec;
}

//averages the velocity of the target boid with its neighbors
Eigen::Vector3d velocityMatch(Animator& animator, Bord& target, vector<Bord> neighbors){
    Eigen::Vector3d veloVec(0.0, 0.0, 0.0);
    if(neighbors.empty()){
        return veloVec;
    }

    int count = 0;

    for(Bord& other: neighbors){
        if(&other == &target){
            continue;
        }

        veloVec += other.velo;
        count++;
    }

    veloVec /= count;
    veloVec -= target.velo;

    return veloVec;
}

//modifies position to have boids "flock" together
Eigen::Vector3d flockCentering(Animator& animator, Bord& target, vector<Bord> neighbors){
    Eigen::Vector3d centerVec(0.0, 0.0, 0.0);
    if(neighbors.empty()){
        return centerVec;
    }
    int count = 0;

    for(Bord& other: neighbors){
        if(&other == &target){
            continue;
        }

        centerVec += other.velo;
        count++;
    }

    centerVec /= count;
    centerVec = (centerVec - target.pos).normalized();


    return centerVec;
}


//generates all frames based on length variable
void calcFrames(Animator& animator){
    Frame start;
    start.bordVec = animator.bordVec;
    animator.frames.push_back(start);
    for(int i = 1; i < animator.length; i++){
        Frame curr;
        for(long long unsigned int j = 0; j < animator.bordVec.size(); j++){

            //Bord temp;
            vector<Bord> neighbors = findNeighbors(animator, animator.bordVec.at(j));
            Eigen::Vector3d force(0.0,0.0,0.0);


            // do collision
            Eigen::Vector3d collisionF = collisionAvoid(animator, animator.bordVec.at(j), neighbors);
            collisionF = animator.collision * collisionF;

            // velocity matching
            Eigen::Vector3d matchF = velocityMatch(animator, animator.bordVec.at(j), neighbors);
            matchF = animator.velocity * matchF;

            // flocking
            Eigen::Vector3d centerF = flockCentering(animator, animator.bordVec.at(j), neighbors);
            centerF = animator.centering * centerF;



            //calculate total force modifications
            force = collisionF + matchF + centerF;

            animator.bordVec.at(j).velo += (force / animator.mass) * animator.dt;
            animator.bordVec.at(j).velo *= animator.damping;
            animator.bordVec.at(j).pos += animator.bordVec.at(j).velo * animator.dt;
            enforceBounds(animator.bordVec.at(j));

            curr.bordVec.push_back(animator.bordVec.at(j));
        }
        animator.frames.push_back(curr);
    }
}

//main argc unused
int main(int argc, char* argv[]){
    Animator animator;
    parseFile(animator, argv[1]);
    calcFrames(animator);
    writeFile(animator, argv[2]);
    return 0;
}
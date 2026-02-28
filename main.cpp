#include <iostream>
#include <map>
#include <string>
#include <memory>
#include <vector>
#include <cassert>
#include <array>
#include <mutex>
#include <thread>
#include <math.h>

#include "robot_joint_classes.h"

using namespace std;
// Optional: helper to sleep like a sim timestep
static void sleep_dt(double dt_sec) {
    using namespace std::chrono;
    std::this_thread::sleep_for(duration_cast<milliseconds>(duration<double>(dt_sec)));
}

// Create a templet NOde Class
template<typename T>
class NodeS{
public:
    T data;
    NodeS<T>* next;

    NodeS(T value){
        data = value;
        next = nullptr;
        std::cout << " Create node "<<data <<std::endl;
    }
    // methond to dsiple the node

    void display(){
        std::cout<<"Node contains:" << data <<std::endl;
    }

    void linkTo(NodeS<T>* nextNode){
        next = nextNode;
        std::cout << "linked to next node" << std::endl;
    }

};


class Node{

public:
    int data;
    Node* next;

    Node(int x){
        data = x;
        next = nullptr;
    }

};




// func to remove the kth node in the linked list
Node* deleteK(Node* head, int k){

    if (head == nullptr || k<=0) {
        return head;
    }

    Node* curr = head;
    Node* prev = nullptr;


    int count = 0;
    while (curr!=nullptr) {
        count = count + 1;

        if (count %k ==0){

            prev->next = curr->next;

        }
        else
        {
            prev = curr;
            //head = curr->next;
        }
        curr = curr->next;

    }

    return head;


};

void printList(Node* head){

    Node* curr = head;
    while(curr != nullptr){
        cout<<curr->data<< " ";
        curr = curr->next;
    }

}


int main() {
    Robot<double> myRobot;

    // Create and link joints
    auto base   = std::make_shared<Joint<double>>(0.0, "Base");
    auto joint1 = std::make_shared<Joint<double>>(1.0, "Joint1");
    auto joint2 = std::make_shared<Joint<double>>(2.0, "Joint2");
    auto joint3 = std::make_shared<Joint<double>>(3.0, "Joint3");
    auto joint4 = std::make_shared<Joint<double>>(4.0, "Joint4");
    auto joint5 = std::make_shared<Joint<double>>(5.0, "Joint5");
    auto joint6 = std::make_shared<Joint<double>>(6.0, "Joint6");

    // Link them in a chain
    base->next = joint1;
    joint1->next = joint2;
    joint2->next = joint3;
    joint3->next = joint4;
    joint4->next = joint5;
    joint5->next = joint6;

    // Set pose for each joint using helper
    base->setJointPose(base,   0, 0, 0, 0, 0, 0);
    joint1->setJointPose(joint1, 1, 0, 0, 0, 0, 0);
    joint2->setJointPose(joint2, 1, 0, 0, 0, 0, 0);
    joint3->setJointPose(joint3, 1, 0, 0, 0, 0, 0);
    joint4->setJointPose(joint4, 1, 0, 0, 0, 0, 0);
    joint5->setJointPose(joint5, 1, 0, 0, 0, 0, 0);
    joint6->setJointPose(joint6, 1, 0, 0, 0, 0, 0);

    // Set base and update
    myRobot.setBase(base);
    myRobot.updateAllTransfroms();
    myRobot.PrintAllTransforms();

    // Run threaded transform update and print
    std::thread t1(&Robot<double>::transformThread, &myRobot, std::ref(myRobot));
    std::thread t2(&Robot<double>::printThread, &myRobot, std::ref(myRobot));

    t1.join();
    t2.join();

    std::cout << "Final transform of joint6:\n";
    joint6->printMatrix(joint6->Jhmat);




    // Create a hard-coded linked list:
    // 1 -> 2 -> 3 -> 4 -> 5 -> 6
    Node* head = new Node(1);
    head->next = new Node(2);
    head->next->next = new Node(3);
    head->next->next->next = new Node(4);
    head->next->next->next->next = new Node(5);
    head->next->next->next->next->next = new Node(6);
    int k = 2;
    head = deleteK(head, k);
    printList(head);

    std::cout << "=== Template Node Example ===" << std::endl;

    // Creating integer nodes
    std::cout << "\n--- Integer Nodes ---" << std::endl;
    NodeS<int> node1(10);        // T becomes int
    NodeS<int> node2(20);        // T becomes int
    NodeS<int> node3(30);        // T becomes int

    // Link them together
    node1.linkTo(&node2);
    node2.linkTo(&node3);

    // Display the chain
    std::cout << "Traversing integer chain:" << std::endl;
    NodeS<int>* current = &node1;
    while (current != nullptr) {
        current->display();
        current = current->next;
    }

    // Creating string nodes
    std::cout << "\n--- String Nodes ---" << std::endl;
    NodeS<std::string> strNode1("Hello");    // T becomes std::string
    NodeS<std::string> strNode2("World");    // T becomes std::string

    strNode1.linkTo(&strNode2);

    std::cout << "Traversing string chain:" << std::endl;
    NodeS<std::string>* strCurrent = &strNode1;
    while (strCurrent != nullptr) {
        strCurrent->display();
        strCurrent = strCurrent->next;
    }

    // Creating double nodes
    std::cout << "\n--- Double Nodes ---" << std::endl;
    NodeS<double> doubleNode1(3.14);        // T becomes double
    NodeS<double> doubleNode2(2.71);        // T becomes double

    doubleNode1.linkTo(&doubleNode2);

    std::cout << "Traversing double chain:" << std::endl;
    NodeS<double>* doubleCurrent = &doubleNode1;
    while (doubleCurrent != nullptr) {
        doubleCurrent->display();
        doubleCurrent = doubleCurrent->next;
    }

    std::cout << "\n=== Key Points ===" << std::endl;
    std::cout << "1. Same Node template works with int, string, and double" << std::endl;
    std::cout << "2. Each type creates a separate class internally" << std::endl;
    std::cout << "3. Type safety: can't mix Node<int> with Node<string>" << std::endl;
    std::cout << "4. No runtime overhead - templates resolved at compile time" << std::endl;

    // ---- Simulation parameters ----
    const double dt = 0.01;     // 10ms step
    const double T  = 5.0;      // run 5 seconds
    double t = 0.0;

    // If you want "real time-ish"
    const bool realtime = true;

    // ---- Simulation loop ----
    while (t <= T) {
        // Example "motion":
        // We'll animate yaw (rotation about Z) at each joint with different amplitudes/frequencies.
        // NOTE: In your current design, roll/pitch/yaw are part of the FULL local transform.
        // So if you change yaw, you're effectively rotating that joint frame relative to parent.
        const double yaw1 = 0.50 * std::sin(2.0 * M_PI * 0.5 * t);  // 0.5 Hz
        const double yaw2 = 0.30 * std::sin(2.0 * M_PI * 0.7 * t);  // 0.7 Hz
        const double yaw3 = 0.20 * std::sin(2.0 * M_PI * 1.1 * t);  // 1.1 Hz
        const double yaw4 = 0.15 * std::sin(2.0 * M_PI * 0.9 * t);
        const double yaw5 = 0.10 * std::sin(2.0 * M_PI * 0.4 * t);
        const double yaw6 = 0.08 * std::sin(2.0 * M_PI * 0.6 * t);

        // Keep the same translation offsets (1,0,0) but update yaw each step
        // Base fixed
        base->setJointPose(base,   0, 0, 0, 0, 0, 0);

        joint1->setJointPose(joint1, 1, 0, 0, 0, 0, yaw1);
        joint2->setJointPose(joint2, 1, 0, 0, 0, 0, yaw2);
        joint3->setJointPose(joint3, 1, 0, 0, 0, 0, yaw3);
        joint4->setJointPose(joint4, 1, 0, 0, 0, 0, yaw4);
        joint5->setJointPose(joint5, 1, 0, 0, 0, 0, yaw5);
        joint6->setJointPose(joint6, 1, 0, 0, 0, 0, yaw6);

        // Forward kinematics propagation
        myRobot.updateAllTransfroms();

        // Print end-effector (joint6) pose occasionally
        // End-effector position is in WorldHmat[0..2][3]
        static int step = 0;
        if (step % 50 == 0) { // every 0.5s with dt=0.01
            const auto& EE = joint6->WorldHmat;
            std::cout << "t=" << t
                      << "  EE position = ("
                      << EE[0][3] << ", "
                      << EE[1][3] << ", "
                      << EE[2][3] << ")\n";

            // If you want the full matrix:
            // std::cout << "EE WorldHmat:\n";
            // joint6->printMatrix(EE);
            // std::cout << "\n";
        }

        ++step;
        t += dt;

        if (realtime) sleep_dt(dt);
    }

    std::cout << "\nFinal end-effector WorldHmat:\n";
    joint6->printMatrix(joint6->WorldHmat);



    return 0;
}

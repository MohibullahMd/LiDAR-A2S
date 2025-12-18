#ifndef __DISPPER3D_H__ 
#define __DISPPER3D_H__ 

#include <stdio.h>
#include <stdlib.h>
#include <opencv2/opencv.hpp>
#include <windows.h>
#include <vector>
#include <GL/freeglut.h>

#include "DispObjClass.h"

#define BUFSIZE 256

// ============================================================================
// Mouse state
// Stores mouse button state, position, and drag information.
// ============================================================================
struct MouseState {
    int state;
    int button;
    int option;
    int x;
    int y;
    bool mouseFlag1, mouseFlag2, mouseFlag3;  // Left, middle, right button pressed
    int xStart, yStart;                       // Drag start position
};

// ============================================================================
// Keyboard state
// Stores key input and mouse position at key press.
// ============================================================================
struct KeyState {
    unsigned char key;
    int SpKey;
    int x;
    int y;
};

// ============================================================================
// Camera / view state
// Parameters for an orbit-style 3D camera.
// ============================================================================
struct ViewState {
    float dis;         // Camera distance (zoom)
    float twist;       // Roll angle
    float elevation;   // Pitch angle
    float azimuth;     // Yaw angle
    float xlook;       // View offset in X
    float ylook;       // View offset in Y
};

// ============================================================================
// Window state
// Stores window dimensions.
// ============================================================================
struct WindowState {
    int w, h, wh;
};

// ============================================================================
// Draw 3D coordinate axes
// X = red, Y = green, Z = blue.
// ============================================================================
void drawAxis() {
    glBegin(GL_LINES);

    // X-axis
    glColor4f(1.0f, 0.0f, 0.0f, 1.0f);
    glVertex3f(0.0, 0.0, 0.0);
    glVertex3f(1.0, 0.0, 0.0);

    // Y-axis
    glColor4f(0.0f, 1.0f, 0.0f, 1.0f);
    glVertex3f(0.0, 0.0, 0.0);
    glVertex3f(0.0, 1.0, 0.0);

    // Z-axis
    glColor4f(0.0f, 0.0f, 1.0f, 1.0f);
    glVertex3f(0.0, 0.0, 0.0);
    glVertex3f(0.0, 0.0, 1.0);

    glEnd();
}

// ============================================================================
// 3D display class
// Renders 3D objects using OpenGL/FreeGLUT and supports interactive control.
// ============================================================================
class Dispper3D {
private:
    // Interaction and view state
    static MouseState  m_Mouse;
    static KeyState    m_KeyState;
    static ViewState   m_ViewState;
    static WindowState m_WinState;

    // 3D scene data
    static cv::Point3f origin;          // Current rotation center
    static cv::Point3f clicked_point;   // Last picked 3D point
    static std::multimap<std::string, Obj3D_Disp*> ObjData;

    // Threading
    HANDLE m_hThDispperProcess;
    HANDLE m_hEvDispperProcessStop;
    static CRITICAL_SECTION cs;

    // ========================================================================
    // Initialize camera/view state to default values.
    // ========================================================================
    static void initViewState() {
        m_ViewState.dis = 0.0f;
        m_ViewState.twist = 0.0f;
        m_ViewState.elevation = 0.0f;
        m_ViewState.azimuth = 0.0f;
        m_ViewState.xlook = 0.0f;
        m_ViewState.ylook = 0.0f;
    }

    // ========================================================================
    // Evaluate OpenGL selection buffer for object picking.
    // Returns 1 if at least one hit is found, -1 otherwise.
    // ========================================================================
    static int SELECT_HITS(int hits, GLuint* buf) {
        if (hits <= 0) return -1;

        int name = buf[3];
        int depth = buf[1];

        for (int i = 1; i < hits; i++) {
            if (buf[i * 4 + 1] < GLuint(depth)) {
                name = buf[i * 4 + 3];
                depth = buf[i * 4 + 1];
            }
        }
        return 1;
    }

    // ========================================================================
    // Perform picking at screen coordinates (x, y).
    // Returns 1 if an object is selected, -1 otherwise.
// ========================================================================
    static int pick_up(int x, int y) {
        GLint viewport[4];
        glGetIntegerv(GL_VIEWPORT, viewport);

        GLuint selectBuf[BUFSIZE];
        glSelectBuffer(BUFSIZE, selectBuf);

        glRenderMode(GL_SELECT);
        glInitNames();

        glMatrixMode(GL_PROJECTION);
        glPushMatrix();
        glLoadIdentity();

        gluPickMatrix(x, viewport[3] - y, 5.0, 5.0, viewport);
        gluPerspective(45.0, (double)viewport[2] / viewport[3], 0.01, 30.0);

        glMatrixMode(GL_MODELVIEW);
        glLoadIdentity();
        polarview();
        drow();

        glMatrixMode(GL_PROJECTION);
        glPopMatrix();
        glMatrixMode(GL_MODELVIEW);

        int hits = glRenderMode(GL_RENDER);
        return SELECT_HITS(hits, selectBuf);
    }

    // ========================================================================
    // Mouse callback.
    // Handles button presses and 3D picking of scene points.
// ========================================================================
    static void myMouseFunc(int button, int state, int x, int y) {

        // Left button: rotation and picking
        if (button == GLUT_LEFT_BUTTON && state == GLUT_DOWN) {
            m_Mouse.xStart = x;
            m_Mouse.yStart = y;
            m_Mouse.mouseFlag1 = GL_TRUE;

            if (pick_up(x, y) > 0) {
                // Convert clicked screen position to 3D coordinates
                GLdouble model[16], proj[16];
                GLint view[4];
                GLfloat z;
                GLdouble ox, oy, oz;

                glGetDoublev(GL_MODELVIEW_MATRIX, model);
                glGetDoublev(GL_PROJECTION_MATRIX, proj);
                glGetIntegerv(GL_VIEWPORT, view);

                glReadPixels(x, m_WinState.wh - y, 1, 1,
                    GL_DEPTH_COMPONENT, GL_FLOAT, &z);

                gluUnProject(x, m_WinState.wh - y, z,
                    model, proj, view, &ox, &oy, &oz);

                clicked_point = cv::Point3f((float)ox, (float)oy, (float)oz);
                m_Mouse.mouseFlag1 = GL_FALSE;
            }
        }
        else {
            m_Mouse.mouseFlag1 = GL_FALSE;
        }

        // Right button: zoom
        if (button == GLUT_RIGHT_BUTTON && state == GLUT_DOWN) {
            m_Mouse.xStart = x;
            m_Mouse.yStart = y;
            m_Mouse.mouseFlag2 = GL_TRUE;
        }
        else {
            m_Mouse.mouseFlag2 = GL_FALSE;
        }

        // Middle button: panning
        if (button == GLUT_MIDDLE_BUTTON && state == GLUT_DOWN) {
            m_Mouse.xStart = x;
            m_Mouse.yStart = y;
            m_Mouse.mouseFlag3 = GL_TRUE;
        }
        else {
            m_Mouse.mouseFlag3 = GL_FALSE;
        }
    }

    // ========================================================================
    // Mouse motion callback.
    // Implements rotation, zoom, and panning during mouse drag.
// ========================================================================
    static void myMouseMotion(int x, int y) {
        if (!m_Mouse.mouseFlag1 && !m_Mouse.mouseFlag2 && !m_Mouse.mouseFlag3)
            return;

        int xdis = x - m_Mouse.xStart;
        int ydis = y - m_Mouse.yStart;

        // Sensitivity parameters
        double a = -0.2;   // rotation speed
        double b = -0.01;  // zoom speed
        double c = 0.001;  // pan speed

        // Left button: rotation
        if (m_Mouse.mouseFlag1) {
            m_ViewState.elevation += (float)(ydis * a);
            m_ViewState.azimuth += (float)(xdis * a);
        }

        // Right button: zoom
        if (m_Mouse.mouseFlag2) {
            m_ViewState.dis += (float)(ydis * b);
        }

        // Middle button: panning
        if (m_Mouse.mouseFlag3) {
            m_ViewState.ylook += (float)(ydis * c);
            m_ViewState.xlook += (float)(xdis * -c);
        }

        m_Mouse.xStart = x;
        m_Mouse.yStart = y;
        glutPostRedisplay();
    }

    // ========================================================================
    // Apply view transform using the current camera parameters.
    // Implements an orbiting camera around the 'origin' point.
// ========================================================================
    static void polarview(void) {
        glTranslatef(-m_ViewState.xlook, -m_ViewState.ylook, 0.0f);
        glTranslatef(0.0, 0.0, m_ViewState.dis);
        glRotatef(-m_ViewState.twist, 0.0, 0.0, 1.0);
        glRotatef(-m_ViewState.elevation, 1.0, 0.0, 0.0);
        glRotatef(-m_ViewState.azimuth, 0.0, 1.0, 0.0);
        glTranslatef(-origin.x, -origin.y, -origin.z);
    }

    // ========================================================================
    // Draw all 3D elements in the scene (axes and registered objects).
// ========================================================================
    static void drow(void) {
        glPushMatrix();
        drawAxis();
        glPopMatrix();

        glEnable(GL_DEPTH_TEST);

        EnterCriticalSection(&cs);
        for (auto ite = ObjData.begin(); ite != ObjData.end(); ite++)
            ite->second->draw();
        LeaveCriticalSection(&cs);
    }

    // ========================================================================
    // GLUT display callback.
// ========================================================================
    static void display(void) {
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
        glMatrixMode(GL_MODELVIEW);
        glLoadIdentity();
        polarview();
        drow();
        glDisable(GL_DEPTH_TEST);
        glutSwapBuffers();
    }

    // ========================================================================
    // GLUT resize callback.
// ========================================================================
    static void resize(int w, int h) {
        m_WinState.wh = h;
        glViewport(0, 0, w, h);
        glLoadIdentity();
        glOrtho(-w / 200.0, w / 200.0,
            -h / 200.0, h / 200.0,
            -1.0, 1.0);
    }

    // ========================================================================
    // Keyboard callback.
    // 'c' cycles through objects and sets the rotation center accordingly.
// ========================================================================
    static void myKey(unsigned char key, int x, int y) {
        int objNum = ObjData.size();
        static int index = 0;

        switch (key) {
        case 'c':
            index = (++index) % (objNum + 1);
            fprintf(stderr, "num %d, idx %d\n", objNum + 1, index);

            if (index == 0) {
                origin = cv::Point3f(0.0f, 0.0f, 0.0f);
            }
            else {
                auto ite = ObjData.begin();
                for (int i = 1; i < index; i++) ite++;
                origin = ite->second->getCenterPoint();
            }
            initViewState();
            break;
        }
    }

    // ========================================================================
    // GLUT idle callback: request continuous redraw.
// ========================================================================
    static void idle(void) {
        glutPostRedisplay();
    }

    // ========================================================================
    // Initialize OpenGL/GLUT window and projection.
// ========================================================================
    void myInit(char* progname) {
        const int width = 500;
        const int height = 500;
        float aspect = (float)width / (float)height;

        glutInitWindowPosition(0, 0);
        glutInitWindowSize(width, height);
        glutInitDisplayMode(GLUT_RGBA | GLUT_DEPTH | GLUT_DOUBLE);
        glutCreateWindow(progname);

        glClearColor(0.0, 0.0, 0.0, 1.0);
        glShadeModel(GL_SMOOTH);

        glMatrixMode(GL_PROJECTION);
        glLoadIdentity();
        gluPerspective(45.0, aspect, 0.01, 1000.0);
        glMatrixMode(GL_MODELVIEW);
        polarview();

        glEnable(GL_LIGHT0);
        glutSetOption(GLUT_ACTION_ON_WINDOW_CLOSE,
            GLUT_ACTION_GLUTMAINLOOP_RETURNS);
    }

    static DWORD WINAPI ProcessThread(PVOID pParam);

public:
    // ========================================================================
    // Constructor.
    // Initializes internal state and starts the display thread.
// ========================================================================
    Dispper3D() {
        initViewState();

        m_Mouse.mouseFlag1 = GL_FALSE;
        m_Mouse.mouseFlag2 = GL_FALSE;
        m_Mouse.mouseFlag3 = GL_FALSE;

        origin = cv::Point3f(0.0f, 0.0f, 0.0f);
        clicked_point = cv::Point3f(0.0f, 0.0f, 0.0f);

        InitializeCriticalSection(&cs);
        m_hEvDispperProcessStop = CreateEvent(NULL, TRUE, FALSE, NULL);
        m_hThDispperProcess =
            CreateThread(NULL, 0, ProcessThread, this, 0, NULL);
    }

    // ========================================================================
    // Destructor.
// ========================================================================
    ~Dispper3D() {
        glutLeaveMainLoop();
        WaitForSingleObject(m_hThDispperProcess, INFINITE);
        DeleteCriticalSection(&cs);

        for (auto ite = ObjData.begin(); ite != ObjData.end(); ite++)
            delete ite->second;

        ObjData.clear();
    }

    // ========================================================================
    // Public object management functions.
// ========================================================================
    int  newObj(std::string str, Obj3D_Disp* Obj);
    int  delObj(std::string str);
    int  delAll(void);
    int  updateObj(std::string str, Obj3D_Disp* Obj);
    bool getClick(cv::Point3f& point);
};

// ============================================================================
// Static member definitions
// ============================================================================
CRITICAL_SECTION Dispper3D::cs;
cv::Point3f Dispper3D::origin, Dispper3D::clicked_point;

MouseState  Dispper3D::m_Mouse;
KeyState    Dispper3D::m_KeyState;
ViewState   Dispper3D::m_ViewState;
WindowState Dispper3D::m_WinState;
std::multimap<std::string, Obj3D_Disp*> Dispper3D::ObjData;

// ============================================================================
// Register a new 3D object (thread-safe).
// ============================================================================
int Dispper3D::newObj(std::string str, Obj3D_Disp* Obj) {
    EnterCriticalSection(&cs);
    Obj3D_Disp* Obj_ = Obj->clone();
    ObjData.insert(std::make_pair(str, Obj_));
    LeaveCriticalSection(&cs);
    return 0;
}

// ============================================================================
// Remove a specified 3D object identified by its string key.
// ============================================================================
int Dispper3D::delObj(std::string str) {
    EnterCriticalSection(&cs);
    auto ite = ObjData.find(str);

    if (ite == ObjData.end()) {
        fprintf(stderr, "Cannot find object: %s\n", str.c_str());
        LeaveCriticalSection(&cs);
        return -1;
    }

    delete ite->second;
    ObjData.erase(ite);
    LeaveCriticalSection(&cs);
    return 0;
}

// ============================================================================
// Remove all registered 3D objects.
// ============================================================================
int Dispper3D::delAll() {
    EnterCriticalSection(&cs);
    auto ite = ObjData.begin();
    while (ite != ObjData.end()) {
        delete ite->second;
        ObjData.erase(ite++);
    }
    LeaveCriticalSection(&cs);
    return 0;
}

// ============================================================================
// Update an existing object if present; otherwise create a new one.
// ============================================================================
int Dispper3D::updateObj(std::string str, Obj3D_Disp* Obj) {
    auto ite = ObjData.find(str);
    if (ite == ObjData.end()) {
        newObj(str, Obj);
        return 0;
    }

    EnterCriticalSection(&cs);
    // Update the stored object using the values of the provided object.
    ite->second->update(Obj);
    LeaveCriticalSection(&cs);

    return 0;
}

// ============================================================================
// Retrieve the last clicked 3D point (if available).
// Returns true if a new point was available, false otherwise.
// ============================================================================
bool Dispper3D::getClick(cv::Point3f& dst) {
    cv::Point3f zero(0.0f, 0.0f, 0.0f);
    if (clicked_point == zero) return false;

    dst = clicked_point;
    clicked_point = zero;

    fprintf(stdout, "click %f %f %f\n", dst.x, dst.y, dst.z);
    return true;
}

// ============================================================================
// Display thread entry point. Initializes GLUT and enters the main loop.
// ============================================================================
DWORD WINAPI Dispper3D::ProcessThread(LPVOID pParam) {
    Dispper3D* pthis = (Dispper3D*)pParam;
    int argc = 1;
    const char* argv[] = { "MyApp", NULL };

    glutInit(&argc, (char**)argv);
    pthis->myInit((char*)"Dispper3D");

    glutDisplayFunc(pthis->display);
    glutReshapeFunc(pthis->resize);
    glutMouseFunc(pthis->myMouseFunc);
    glutMotionFunc(pthis->myMouseMotion);
    glutKeyboardFunc(pthis->myKey);
    glutIdleFunc(pthis->idle);

    glutMainLoop();
    return 0;
}

#endif

// 自己的联调入口。唐政宇的数据是文件内 static，包含原文件即可读取，无须改动 tang/。
// 本工程只编译本文件，不要同时编译另外两个 cpp，也不定义 GI_DEMO。
#define main tangStandaloneMain
#include "tang/PBL_Lighting.cpp"
#undef main
#include "GI.cpp"

namespace bridge {
gi::Vec3 rgb(const Vec3& v) { return {v.x,v.y,v.z}; }

// F 键时复制所有动态状态，后台线程只使用这份快照。
gi::FrameSnapshot captureTangFrame() {
    gi::FrameSnapshot f;
    auto& c=f.camera;
    c.eye=rgb(g_cam.eye); c.center=rgb(g_cam.center); c.up=rgb(g_cam.up);
    c.width=g_cam.W; c.height=g_cam.H;
    c.d=-1;
    c.winY=std::tan(g_cam.fovY*gi::PI/360);
    c.winX=c.winY*c.width/c.height;
    c.nearDist=1e-4; // 与 Camera::project 一致
    f.config.prefix="Tang";
    f.config.workers=std::clamp(int(std::thread::hardware_concurrency()),1,12);
    f.shadows=g_shadows;

    // tri 已按三个面角一组展开。每个角保留独立法线和 UV，避免地球仪接缝合并。
    for (int i=0;i<int(std::size(g_meshes));++i) {
        const auto& src=g_meshes[i];
        gi::Mesh mesh;
        mesh.objectID=src.objectID;
        mesh.materialID=i; // 原场景每个网格内嵌一份材质
        for (const auto& v : src.tri) {
            mesh.faces.push_back(int(mesh.vertices.size()));
            mesh.vertices.push_back(rgb(meshWorld(v,i))); // 包括当前挡板位移
            mesh.normals.push_back(rgb(v.n));
            mesh.texCoords.push_back({v.uv.u*src.mat.uvScale,v.uv.v*src.mat.uvScale});
        }
        auto& mat=f.materials[i];
        mat.kd=rgb(src.mat.Kd); mat.ks=rgb(src.mat.Ks);
        mat.shininess=src.mat.shin;
        int id=src.mat.texId;
        if (g_texOn && id>=0 && id<int(std::size(g_tex)) && g_tex[id].ok()) {
            const auto& t=g_tex[id];
            mat.textureEnabled=true;
            mat.texture.width=t.w; mat.texture.height=t.h;
            mat.texture.pixels=t.rgb;
            mat.texture.clampV=true;
        }
        f.scene.objects.push_back(std::move(mesh));
    }
    f.useLightList=true;
    for (const auto& l : g_lights) {
        gi::LightState p;
        p.position=rgb(l.pos); p.color=rgb(l.color); // 原光色已含强度
        p.kc=l.kc; p.kl=l.kl; p.kq=l.kq; p.enabled=l.enabled;
        f.lights.push_back(p);
    }
    f.areaLights.push_back({rgb(g_area.pos),rgb(g_area.color),g_area.halfX,
                            g_area.halfZ,g_area.N,g_area.enabled});
    return f;
}

// 原窗口保留原有键位，F 计算或返回，空格对照直接光与一次回弹。
std::future<gi::Result> job;
gi::Result result;
bool showing=false, combined=true;
void title() {
    glutSetWindowTitle(job.valid() ? "CPU GI rendering..." : !showing ?
        "Tang | F: CPU GI   G: shading" : combined ?
        "CPU GI | Space: direct   F: return" : "CPU direct | Space: GI   F: return");
}
void draw() {
    if (!showing) { display(); return; }
    const auto& image=combined ? result.combined : result.direct;
    glClear(GL_COLOR_BUFFER_BIT);
    glMatrixMode(GL_PROJECTION); glLoadIdentity();
    glMatrixMode(GL_MODELVIEW); glLoadIdentity();
    glOrtho(0,VIEW_W,0,VIEW_H,-1,1);
    glBegin(GL_POINTS);
    for (int y=0;y<VIEW_H;++y) for (int x=0;x<VIEW_W;++x) {
        auto c=image[size_t(y*result.height/VIEW_H)*result.width+x*result.width/VIEW_W];
        glColor3ub(gi::displayByte(c.x),gi::displayByte(c.y),gi::displayByte(c.z));
        glVertex2i(x,VIEW_H-1-y);
    }
    glEnd();
    glutSwapBuffers();
}
void poll(int) {
    if (job.wait_for(std::chrono::seconds(0))!=std::future_status::ready) {
        glutTimerFunc(60,poll,0);
        return;
    }
    try {
        result=job.get();
        showing=combined=true;
    } catch (const std::exception& e) { std::cerr<<e.what()<<std::endl; }
    title(); glutPostRedisplay();
}
void key(unsigned char k,int x,int y) {
    if (k=='f' || k=='F') {
        if (job.valid()) return;
        if (showing) showing=false;
        else try {
            job=std::async(std::launch::async,[f=captureTangFrame()]{return gi::startGI(f);});
            glutTimerFunc(60,poll,0);
        } catch (const std::exception& e) { std::cerr<<e.what()<<std::endl; }
    } else if (showing && k==' ') combined=!combined;
    else {
        showing=false;
        keyboard(k,x,y);
    }
    title(); glutPostRedisplay();
}

// 对照原始 Phong 实现，关闭阴影以隔离灯光、材质与贴图转换误差。
void test() {
    g_shadows=false;
    g_lights[1].enabled=true;
    g_meshes[0].mat.Ks=Vec3(0.1,0.4,0.7);
    auto f=captureTangFrame();
    gi::BVH bvh(f.scene);
    gi::SurfacePoint p{};
    p.material=&f.materials.at(0);
    p.normal=p.geometricNormal={0,1,0};
    p.albedo=gi::textureSample(p.material->texture,{0.37,0.52});
    Vec3 kd=kdEffAt(g_meshes[0].mat,Vec2(0.37/4,0.52/4),nullptr,nullptr);
    for (int mode=0;mode<8;++mode) {
        g_lights[0].enabled=f.lights[0].enabled=(mode&1)!=0;
        g_lights[1].enabled=f.lights[1].enabled=(mode&2)!=0;
        g_area.enabled=f.areaLights[0].enabled=(mode&4)!=0;
        auto a=gi::computeDirect(f,bvh,p,{0,1,0},true);
        auto b=shadeSurface(Vec3(),Vec3(0,1,0),Vec3(0,1,0),kd,g_meshes[0].mat.Ks,
                            g_meshes[0].mat.shin,nullptr)-g_ambient;
        auto delta=a.diffuse+a.specular-rgb(b);
        if (gi::dot(delta,delta)>1e-18) throw std::runtime_error("Phong mismatch");
    }
    g_pose=1;
    auto moved=captureTangFrame();
    auto d=moved.scene.objects[2].vertices[0]-f.scene.objects[2].vertices[0];
    if (gi::dot(d,d)==0) throw std::runtime_error("Occluder did not move");
    std::cout<<"PASS: 8 light combinations, RGB Phong, texture, blocker offset\n";
}
} // namespace bridge

int main(int argc,char** argv) {
    try {
        if (!g_tex[0].load("textures/checker.bmp") || !g_tex[1].load("textures/earth.bmp"))
            throw std::runtime_error("Missing textures in working directory");
        buildScene();
        g_cam.W=VIEW_W; g_cam.H=VIEW_H; g_cam.setup();
        g_zbuf.init(VIEW_W,VIEW_H);
        g_smap[0].init(SMAP_RES,SMAP_RES); g_smap[1].init(SMAP_RES,SMAP_RES);
        g_smap[2].init(SMAP_AREA,SMAP_AREA);
        resetAll();
        if (argc>1 && std::string(argv[1])=="--test") {
            auto f=bridge::captureTangFrame();
            bridge::test();
            auto r=gi::startGI(f);
            std::cout<<"Rendered "<<r.width<<"x"<<r.height<<" probe="<<r.objectID<<std::endl;
            return r.face<0;
        }
        glutInit(&argc,argv);
        glutInitDisplayMode(GLUT_DOUBLE|GLUT_RGB);
        glutInitWindowSize(VIEW_W,VIEW_H);
        glutCreateWindow("Tang | F: CPU GI   G: shading");
        glutDisplayFunc(bridge::draw);
        glutKeyboardFunc(bridge::key);
        glutMainLoop();
        return 0;
    } catch (const std::exception& e) { std::cerr<<e.what()<<std::endl; return 1; }
}

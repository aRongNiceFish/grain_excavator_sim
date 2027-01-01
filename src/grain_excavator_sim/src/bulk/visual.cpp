#include <gazebo/common/Plugin.hh>
#include <gazebo/rendering/Scene.hh>
#include <gazebo/rendering/Visual.hh>
#include <gazebo/transport/transport.hh>
#include <OgreManualObject.h>
#include <OgreSceneManager.h>
#include <OgreSceneNode.h>
#include <mutex>

namespace gazebo {
// Runs in the sensor scene as well as gzclient. Only touch OGRE from the
// rendering thread. A new message replaces any older unrendered snapshot.
class BulkVisual final : public VisualPlugin {
  std::weak_ptr<rendering::Visual> owner;
  Ogre::ManualObject *mesh=nullptr;
  std::mutex mutex;
  boost::shared_ptr<const msgs::PointCloud> next;
  transport::NodePtr bus;
  transport::SubscriberPtr sub;
  event::ConnectionPtr connection;
  void receive(ConstPointCloudPtr &msg) {
    std::lock_guard<std::mutex> guard(mutex);
    next=msg;
  }
  void draw() {
    boost::shared_ptr<const msgs::PointCloud> msg;
    { std::lock_guard<std::mutex> guard(mutex); msg.swap(next); }
    auto v=owner.lock();
    if (!v || !msg || msg->points_size()<1) return;
    auto &header=msg->points(0);
    const int n=header.x(), end=header.z();
    const double dx=header.y();
    if (n<2 || n>1024 || end<1 || end>msg->points_size() || !(dx>0.)) return;
    std::vector<float> z(n*n);
    for (int a=1;a<end;++a) {
      const auto &p=msg->points(a);
      if (p.x()>=0 && p.x()<n && p.y()>=0 && p.y()<n)
        z[int(p.x())+n*int(p.y())]=p.z();
    }
    if (!mesh) {
      mesh=v->GetScene()->OgreSceneManager()->createManualObject();
      mesh->setDynamic(true);
      mesh->setCastShadows(false);
      v->GetSceneNode()->attachObject(mesh);
    }
    mesh->clear();
    using V=Ogre::Vector3;
    unsigned count=0;
    auto triangle=[&](V a,V b,V c) {
      if (!count) mesh->begin("Gazebo/Gold",Ogre::RenderOperation::OT_TRIANGLE_LIST);
      const auto normal=(b-a).crossProduct(c-a).normalisedCopy();
      for (const auto &p:{a,b,c}) {
        mesh->position(p.x,p.y,p.z+1); // visual anchor is one metre below floor
        mesh->normal(normal);
      }
      ++count;
    };
    for (int j=0;j<n-1;++j) for (int i=0;i<n-1;++i) {
      const int k=j*n+i;
      if (!(z[k]+z[k+1]+z[k+n]+z[k+n+1]>0)) continue;
      const double x=(i+.5-.5*n)*dx,y=(j+.5-.5*n)*dx;
      V a(x,y,z[k]),b(x+dx,y,z[k+1]),c(x+dx,y+dx,z[k+n+1]),d(x,y+dx,z[k+n]);
      triangle(a,b,c);
      triangle(a,c,d);
    }
    if (count) mesh->end()->setCustomParameter(1,Ogre::Vector4(1000,0,0,0));
    count=0;
    for (int a=end;a<msg->points_size();++a) {
      const auto &p=msg->points(a);
      V o(p.x(),p.y(),p.z()), u(.033,0,0), w(0,.047,0), h(0,0,.032);
      const V ring[]={u,w,-u,-w,u};
      for (int i=0;i<4;++i) {
        triangle(o+h,o+ring[i],o+ring[i+1]);
        triangle(o-h,o+ring[i+1],o+ring[i]);
      }
    }
    if (count) mesh->end()->setCustomParameter(1,Ogre::Vector4(1001,0,0,0));
  }
 public:
  void Load(rendering::VisualPtr v,sdf::ElementPtr) override {
    owner=v;
    bus.reset(new transport::Node);
    bus->Init(v->GetScene()->Name());
    sub=bus->Subscribe("~/bulk/surface",&BulkVisual::receive,this);
    connection=event::Events::ConnectPreRender([this]{ draw(); });
  }
};
GZ_REGISTER_VISUAL_PLUGIN(BulkVisual)
} // namespace gazebo

#include <gazebo/common/Plugin.hh>
#include <gazebo/sensors/GpuRaySensor.hh>
#include <OgreCamera.h>
#include <OgreHardwarePixelBuffer.h>
#include <OgreRenderTexture.h>
#include <OgreSceneNode.h>
#include <OgreTextureManager.h>
#include <OgreViewport.h>

namespace gazebo {
// Gazebo Classic 11 GpuLaser::CreateMesh puts second-pass points on
// pixel boundaries (x=i, y=height-j). On Mesa the top row is clipped
// and ranges are paired with the next elevation. Shift to pixel centers
// *before* Gazebo publishes ranges so every ROS consumer gets the same XYZ.
class GpuRayAlignment final : public SensorPlugin {
 public:
  void Load(sensors::SensorPtr sensor, sdf::ElementPtr) override {
    const auto ray=std::dynamic_pointer_cast<sensors::GpuRaySensor>(sensor);
    if (!ray) gzthrow("GpuRayAlignment requires a gpu_ray sensor");
    const auto name=ray->ScopedName()+"_RttTex_Lasersecond_pass";
    auto texture=Ogre::TextureManager::getSingleton().getByName(name,"General");
    if (texture.isNull() || texture->getWidth()!=unsigned(ray->RangeCount()) ||
        texture->getHeight()!=unsigned(ray->VerticalRangeCount()))
      gzthrow("Unexpected Gazebo Classic laser texture: "+name);
    auto *target=texture->getBuffer()->getRenderTarget();
    if (!target || target->getNumViewports()!=1)
      gzthrow("Unexpected laser viewport: "+name);
    auto *camera=target->getViewport(0)->getCamera();
    if (!camera || camera->getProjectionType()!=Ogre::PT_ORTHOGRAPHIC ||
        !camera->isCustomProjectionMatrixEnabled())
      gzthrow("Unexpected laser projection: "+name);
    auto projection=camera->getProjectionMatrix();
    projection[0][3]+=1.f/texture->getWidth();
    projection[1][3]-=1.f/texture->getHeight();
    camera->setCustomProjectionMatrix(true,projection);
    // CreateCanvas leaves the sampling mesh visible until the first scan.
    // Each laser enables its own canvas for pass two. Hide it initially
    // so the other three lasers cannot see it during their first pass.
    auto *parent=camera->getParentSceneNode();
    if (!parent) gzthrow("Missing laser canvas parent: "+name);
    for (unsigned short i=0;i<parent->numChildren();++i)
      if (auto *canvas=dynamic_cast<Ogre::SceneNode*>(parent->getChild(i)))
        canvas->setVisible(false);
  }
};
GZ_REGISTER_SENSOR_PLUGIN(GpuRayAlignment)
}  // namespace gazebo

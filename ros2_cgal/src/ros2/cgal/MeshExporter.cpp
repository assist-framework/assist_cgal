#include <ros2/cgal/MeshExporter.inl>
#include <ros2/flow/ObjectFactory.h>

namespace ros2::cgal {

int MeshExporterClass = flow::RegisterObject("MeshExporter")
        .add<MeshExporter>();

}
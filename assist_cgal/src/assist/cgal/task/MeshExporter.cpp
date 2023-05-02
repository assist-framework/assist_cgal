#include <assist/cgal/task/MeshExporter.inl>
#include <assist/core/ObjectFactory.h>

namespace assist::cgal {

int MeshExporterClass = core::RegisterObject("MeshExporter")
        .add_task<MeshExporter>();

}
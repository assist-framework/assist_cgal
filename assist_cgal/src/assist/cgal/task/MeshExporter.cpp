#include <assist/cgal/task/MeshExporter.h>
#include <assist/core/ObjectFactory.h>

namespace assist::cgal {

int MeshExporterClass = assist::core::ObjectFactory::RegisterObject()
.add<MeshExporter>("MeshExporter");

}

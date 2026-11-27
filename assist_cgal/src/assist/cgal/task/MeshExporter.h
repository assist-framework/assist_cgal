#pragma once

#include <fstream>
#include <assist/core/model/Base.h>
#include <assist/core/model/nodes/SimpleTaskNode.h>
#include <assist/core/type/FileName.h>
#include <assist/core/type/Quat.h>
#include <assist/core/type/Vec.h>
#include <assist/core/type/vector.h>
#include <assist/core/type/fixed_array.h>
#include <assist/core/type/vector.h>
#include <assist/core/model/tasks/TaskInputs.h>
#include <iomanip>
#include <filesystem>

namespace assist::cgal {

////////////////////////////////// DECLARATION /////////////////////////////////////////////////////
class  MeshExporter : public core::SimpleTaskNode
                    , public core::TaskRequirement_Connected
                    , public core::TaskInput_OnModification
                    , public core::TaskInput_OnTaskValidation

{
public:
    core::Params<std::string> d_fileFormat; ///< File format to use
    core::Params<std::string> d_filename; ///< File format to use
    core::DataLinkIn<std::vector<Vec3d> > d_position; ///< points position (will use points from topology or mechanical state if this is empty)
    core::DataLinkIn<std::vector<Vec2u> > d_edges; ///< write edge topology
    core::DataLinkIn<std::vector<Vec2u> > d_triangles; ///< write triangle topology
    core::DataLinkIn<std::vector<Vec4u> > d_quads; ///< write quad topology
    core::DataLinkIn<std::vector<Vec4u> > d_tetras; ///< write tetra topology
    core::DataLinkIn<std::vector<Vec8u> > d_hexas; ///< write hexa topology

    MeshExporter()
        : core::TaskRequirement_Connected(&d_position)
        , core::TaskInput_OnModification(&d_position,&d_edges,&d_triangles,&d_quads,&d_tetras,&d_hexas)
        , d_fileFormat( _init(std::string("vtk"), "format", "File format to use"))
        , d_filename( _init("filename", "points position (will use points from topology or mechanical state if this is empty)"))
        , d_position( _init("position", "points position (will use points from topology or mechanical state if this is empty)"))
        , d_edges( _init("edges", "write edge topology"))
        , d_triangles( _init("triangles", "write triangle topology"))
        , d_quads( _init("quads", "write quad topology"))
        , d_tetras( _init("tetras", "write tetra topology"))
        , d_hexas( _init("hexas", "write hexa topology"))
    {}

    void on_modification(core::TaskEvent_Modification *) override { execute(); }

    void on_validation(core::TaskEvent_TaskValidation *) override { execute(); }

    void execute() {
        if(!d_position.getValue().size()) return ;

        const bool all = (!d_fileFormat.getValue().compare("ALL"));
        const bool vtkxml = all || (!d_fileFormat.getValue().compare("vtkxml"));
        const bool vtk    = all || (!d_fileFormat.getValue().compare("vtk"));
        std::cout<< "MeshExporter : " << "'" << std::endl
                   << "-" << d_position.getValue().size()  << " points" << std::endl
                   << "-" << (d_edges.isConnected() ? d_edges.getValue().size() : 0)         << " edges" << std::endl
                   << "-" << (d_triangles.isConnected() ? d_triangles.getValue().size() : 0) << " triangles" << std::endl
                   << "-" << (d_quads.isConnected() ? d_quads.getValue().size() : 0)         << " quads" << std::endl
                   << "-" << (d_tetras.isConnected() ? d_tetras.getValue().size() : 0)       << " tetras" << std::endl
                   << "-" << (d_hexas.isConnected() ? d_hexas.getValue().size() : 0)          << " hexas";

        bool res = false ;
        if (vtkxml)
            res = writeMeshVTKXML();
        if (vtk)
            res = writeMeshVTK();

        if (!res) std::cerr << "execution error" << std::endl;
    }

    bool writeMeshVTKXML() {
        std::string filename = std::filesystem::absolute(d_filename.getValue()+".vtu").string();

        std::ofstream outfile(filename.c_str());
        if (!outfile.is_open())
        {
            std::cout<< "MeshExporter : Unable to create file '"<<filename << "'"<<std::endl;
            return false;
        }
        else
        {
            std::cout<< "Exporting a mesh in '" << filename <<std::endl;
        }

        outfile << std::setprecision (9);

        auto & pointsPos = d_position.getValue();

        const size_t nbp = pointsPos.size();

        size_t numberOfCells;
        numberOfCells = (d_edges.isConnected() ? d_edges.getValue().size() : 0)
                      + (d_triangles.isConnected() ? d_triangles.getValue().size() : 0)
                      + (d_quads.isConnected() ? d_quads.getValue().size() : 0)
                      + (d_tetras.isConnected() ? d_tetras.getValue().size() : 0)
                      + (d_hexas.isConnected() ? d_hexas.getValue().size() : 0);

        //write header
        outfile << "<?xml version=\"1.0\"?>\n";
        outfile << "<VTKFile type=\"UnstructuredGrid\" version=\"0.1\" byte_order=\"BigEndian\">\n";
        outfile << "  <UnstructuredGrid>\n";
        //write piece
        outfile << "    <Piece NumberOfPoints=\"" << nbp << "\" NumberOfCells=\""<< numberOfCells << "\">\n";

        //write points
        outfile << "      <Points>\n";
        outfile << "        <DataArray type=\"Float32\" NumberOfComponents=\"3\" format=\"ascii\">\n";
        for (size_t i=0 ; i<nbp; i++)
        {
            outfile << "          " << pointsPos[i] << "\n";
        }
        outfile << "        </DataArray>\n";
        outfile << "      </Points>\n";
        //write cells
        outfile << "      <Cells>\n";
        //write connectivity
        outfile << "        <DataArray type=\"Int32\" Name=\"connectivity\" format=\"ascii\">\n";
        if (d_edges.isConnected() && d_edges.getValue().size())
        {
            for (unsigned i=0 ; i<d_edges.getValue().size() ; i++)
                outfile << "          " << d_edges.getValue()[i] << "\n";
        }

        if (d_triangles.isConnected() && d_triangles.getValue().size())
        {
            for (unsigned i=0 ; i<d_triangles.getValue().size() ; i++)
                outfile << "          " <<  d_triangles.getValue()[i] << "\n";
        }
        if (d_quads.isConnected() && d_quads.getValue().size())
        {
            for (unsigned i=0 ; i<d_quads.getValue().size() ; i++)
                outfile << "          " << d_quads.getValue()[i] << "\n";
        }
        if (d_tetras.isConnected() && d_tetras.getValue().size())
        {
            for (unsigned i=0 ; i<d_tetras.getValue().size() ; i++)
                outfile << "          " <<  d_tetras.getValue()[i] << "\n";
        }
        if (d_hexas.isConnected() && d_hexas.getValue().size())
        {
            for (unsigned i=0 ; i<d_hexas.getValue().size() ; i++)
                outfile << "          " <<  d_hexas.getValue()[i] << "\n";
        }
        outfile << "        </DataArray>\n";
        //write offsets
        int num = 0;
        outfile << "        <DataArray type=\"Int32\" Name=\"offsets\" format=\"ascii\">\n";
        outfile << "          ";
        if (d_edges.isConnected() && d_edges.getValue().size())
        {
            for (unsigned i=0 ; i<d_edges.getValue().size() ; i++)
            {
                num += 2;
                outfile << num << ' ';
            }
        }
        if (d_triangles.isConnected() && d_triangles.getValue().size())
        {
            for (unsigned i=0 ; i<d_triangles.getValue().size() ; i++)
            {
                num += 3;
                outfile << num << ' ';
            }
        }
        if (d_quads.isConnected() && d_quads.getValue().size())
        {
            for (unsigned i=0 ; i<d_quads.getValue().size() ; i++)
            {
                num += 4;
                outfile << num << ' ';
            }
        }
        if (d_tetras.isConnected() && d_tetras.getValue().size())
        {
            for (unsigned i=0 ; i<d_tetras.getValue().size() ; i++)
            {
                num += 4;
                outfile << num << ' ';
            }
        }
        if (d_hexas.isConnected() && d_hexas.getValue().size())
        {
            for (unsigned i=0 ; i<d_hexas.getValue().size() ; i++)
            {
                num += 6;
                outfile << num << ' ';
            }
        }
        outfile << "\n";
        outfile << "        </DataArray>\n";
        //write types
        outfile << "        <DataArray type=\"UInt8\" Name=\"types\" format=\"ascii\">\n";
        outfile << "          ";
        if (d_edges.isConnected() && d_edges.getValue().size())
        {
            for (unsigned i=0 ; i<d_edges.getValue().size() ; i++)
                outfile << 3 << ' ';
        }
        if (d_triangles.isConnected() && d_triangles.getValue().size())
        {
            for (unsigned i=0 ; i<d_triangles.getValue().size() ; i++)
                outfile << 5 << ' ';
        }
        if (d_quads.isConnected() && d_quads.getValue().size())
        {
            for (unsigned i=0 ; i<d_quads.getValue().size() ; i++)
                outfile << 9 << ' ';
        }
        if (d_tetras.isConnected() && d_tetras.getValue().size())
        {
            for (unsigned i=0 ; i<d_tetras.getValue().size() ; i++)
                outfile << 10 << ' ';
        }
        if (d_hexas.isConnected() && d_hexas.getValue().size())
        {
            for (unsigned i=0 ; i<d_hexas.getValue().size() ; i++)
                outfile << 12 << ' ';
        }
        outfile << "\n";
        outfile << "        </DataArray>\n";
        outfile << "      </Cells>\n";

        //write end
        outfile << "    </Piece>\n";
        outfile << "  </UnstructuredGrid>\n";
        outfile << "</VTKFile>\n";
        outfile.close();
        std::cout << "MeshExporter : "<< filename << " written" ;
        return true;
    }

    bool writeMeshVTK() {
        std::string filename = std::filesystem::absolute(d_filename.getValue()+".vtk").string();

        std::ofstream outfile(filename.c_str());
        if (!outfile.is_open())
        {
            std::cout<< "MeshExporter : Unable to create file '"<<filename << "'"<<std::endl;
            return false;
        }
        else
        {
            std::cout<< "Exporting a mesh in '" << filename <<std::endl;
        }

        outfile << std::setprecision (9);

        auto & pointsPos = d_position.getValue();


        const size_t nbp = pointsPos.size();


        //Write header
        outfile << "# vtk DataFile Version 2.0\n";

        //write Title
        outfile << "SOFA Exported Mesh file\n";

        //write Data type
        outfile << "ASCII\n";

        //write dataset (geometry, unstructured grid)
        outfile << "DATASET " << "UNSTRUCTURED_GRID\n";

        outfile << "POINTS " << nbp << " float\n";

        //Write Points
        for (size_t i=0 ; i<nbp; i++)
        {
            outfile << pointsPos[i] << "\n";
        }

        //Write Cells
        size_t numberOfCells, totalSize;
        numberOfCells =   (d_edges.isConnected() ? d_edges.getValue().size() : 0)
                        + (d_triangles.isConnected() ? d_triangles.getValue().size() : 0)
                        + (d_quads.isConnected() ? d_quads.getValue().size() : 0)
                        + (d_tetras.isConnected() ? d_tetras.getValue().size() : 0)
                        + (d_hexas.isConnected() ? d_hexas.getValue().size() : 0);
        totalSize = 3*(d_edges.isConnected() ? d_edges.getValue().size() : 0)
                  + 4*(d_triangles.isConnected() ? d_triangles.getValue().size() : 0)
                  + 5*(d_quads.isConnected() ? d_quads.getValue().size() : 0)
                  + 5*(d_tetras.isConnected() ? d_tetras.getValue().size() : 0)
                  + 9*(d_hexas.isConnected() ? d_hexas.getValue().size() : 0);


        outfile << "CELLS " << numberOfCells << ' ' << totalSize << "\n";

        if (d_edges.isConnected() && d_edges.getValue().size())
        {
            for (unsigned i=0 ; i<d_edges.getValue().size() ; i++)
                outfile << 2 << ' ' <<d_edges.getValue()[i] << "\n";
        }

        if (d_triangles.isConnected() && d_triangles.getValue().size())
        {
            for (unsigned i=0 ; i<d_triangles.getValue().size() ; i++)
                outfile << 3 << ' ' <<  d_triangles.getValue()[i] << "\n";
        }
        if (d_quads.isConnected() && d_quads.getValue().size())
        {
            for (unsigned i=0 ; i<d_quads.getValue().size() ; i++)
                outfile << 4 << ' ' << d_quads.getValue()[i] << "\n";
        }

        if (d_tetras.isConnected() && d_tetras.getValue().size())
        {
            for (unsigned i=0 ; i<d_tetras.getValue().size() ; i++)
                outfile << 4 << ' ' <<  d_tetras.getValue()[i] << "\n";
        }
        if (d_hexas.isConnected() && d_hexas.getValue().size())
        {
            for (unsigned i=0 ; i<d_hexas.getValue().size() ; i++)
                outfile << 8 << ' ' <<  d_hexas.getValue()[i] << "\n";
        }

        outfile << "CELL_TYPES " << numberOfCells << "\n";

        if (d_edges.isConnected() && d_edges.getValue().size())
        {
            for (unsigned i=0 ; i<d_edges.getValue().size() ; i++)
                outfile << 3 << "\n";
        }

        if (d_triangles.isConnected() && d_triangles.getValue().size())
        {
            for (unsigned i=0 ; i<d_triangles.getValue().size() ; i++)
                outfile << 5 << "\n";
        }
        if (d_quads.isConnected() && d_quads.getValue().size())
        {
            for (unsigned i=0 ; i<d_quads.getValue().size() ; i++)
                outfile << 9 << "\n";
        }

        if (d_tetras.isConnected() && d_tetras.getValue().size())
        {
            for (unsigned i=0 ; i<d_tetras.getValue().size() ; i++)
                outfile << 10 << "\n";
        }
        if (d_hexas.isConnected() && d_hexas.getValue().size())
        {
            for (unsigned i=0 ; i<d_hexas.getValue().size() ; i++)
                outfile << 12 << "\n";
        }
        std::cout << "MeshExporter : " << filename << " written. " ;

        return true ;
    }

};

} // namespace sofa::component::_meshexporter_


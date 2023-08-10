#pragma once

#include <assist/cgal/task/MeshExporter.h>
#include <iomanip>
#include <fstream>
#include <filesystem>

namespace assist::cgal
{

MeshExporter::MeshExporter()
    : d_fileFormat( initParams(&d_fileFormat,  std::string("vtk"), "format", "File format to use"))
    , d_filename( initParams(&d_filename, "filename", "points position (will use points from topology or mechanical state if this is empty)"))
    , d_position( initLink(&d_position, "position", "points position (will use points from topology or mechanical state if this is empty)"))
    , d_edges( initLink(&d_edges, "edges", "write edge topology"))
    , d_triangles( initLink(&d_triangles,  "triangles", "write triangle topology"))
    , d_quads( initLink(&d_quads,  "quads", "write quad topology"))
    , d_tetras( initLink(&d_tetras,  "tetras", "write tetra topology"))
    , d_hexas( initLink(&d_hexas,  "hexas", "write hexa topology"))
{
    installTask("execute", std::bind(&MeshExporter::execute,this,std::placeholders::_1))
    .addRequirements(core::TaskRequirement_Connected::create({&d_position}))
    .addInputs(core::TaskInput_OnModification::create({&d_position,&d_edges,&d_triangles,&d_quads,&d_tetras,&d_hexas }))
    .addInputs(core::TaskInput_OnTaskValidation::create())
    ;

}


void MeshExporter::execute(core::TaskEvent *)
{
    if(!d_position.getValue().size())
        return ;
    writeMesh() ;
}

bool MeshExporter::writeMesh()
{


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

    return res ;
}


bool MeshExporter::writeMeshVTKXML()
{
    std::string filename = std::filesystem::absolute(d_filename.getValue()+".vtu");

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

bool MeshExporter::writeMeshVTK()
{
    std::string filename = std::filesystem::absolute(d_filename.getValue()+".vtk");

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


}
